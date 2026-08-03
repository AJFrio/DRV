"""SerialLink tests — no real port is ever opened (fake transport + fake clock)."""

from __future__ import annotations

import pytest
import serial
from lane_assist.serial_link import SerialLink
from software.protocol import lap_proto


class FakeClock:
    def __init__(self) -> None:
        self.t = 0.0

    def now(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        self.t += dt


class FakeTransport:
    """Duck-typed stand-in for serial.Serial (write/read/close)."""

    def __init__(self) -> None:
        self.written = bytearray()
        self.inbound = bytearray()
        self.closed = False
        self.fail_writes = False

    def write(self, data: bytes) -> int:
        if self.fail_writes:
            raise serial.SerialException("fake write failure")
        self.written += data
        return len(data)

    def read(self, size: int = 1) -> bytes:
        chunk = bytes(self.inbound[:size])
        del self.inbound[:size]
        return chunk

    def close(self) -> None:
        self.closed = True


def test_setpoint_frame_matches_conformance_vector_v1() -> None:
    # Given a link over a fake transport
    transport, clock = FakeTransport(), FakeClock()
    link = SerialLink(lambda: transport, clock=clock.now)
    # When a +300 decideg setpoint is sent
    link.update_setpoint(300)
    sent = link.maintain()
    # Then the wire bytes are exactly PROTOCOL.md conformance vector V1
    assert sent == b"<S,+00300*67>\n"
    assert bytes(transport.written) == sent


def test_ten_hz_cadence_within_10_percent() -> None:
    # Given a vision loop delivering a fresh setpoint every 100 ms slot
    transport, clock = FakeTransport(), FakeClock()
    link = SerialLink(lambda: transport, clock=clock.now)
    stamps: list[float] = []
    for i in range(30):
        link.update_setpoint(100 + i)
        if link.maintain() is not None:
            stamps.append(clock.t)
        clock.sleep(0.1)
    # Then 30 setpoint frames went out, spaced 100 ms +/- 10%
    assert len(stamps) == 30
    periods = [b - a for a, b in zip(stamps, stamps[1:])]
    mean_period = sum(periods) / len(periods)
    assert 0.09 <= mean_period <= 0.11
    frames = lap_proto.FrameParser().feed(bytes(transport.written))
    assert len(frames) == 30
    assert all(isinstance(f, lap_proto.Setpoint) for f in frames)


def test_maintain_emits_at_most_once_per_period() -> None:
    # Given a link that just sent a frame
    transport, clock = FakeTransport(), FakeClock()
    link = SerialLink(lambda: transport, clock=clock.now)
    link.update_setpoint(50)
    assert link.maintain() is not None
    # When maintain is called again before the period elapses
    # Then nothing more is written
    assert link.maintain() is None
    assert bytes(transport.written) == lap_proto.encode_setpoint(50)


def test_ping_heartbeat_when_no_fresh_setpoint() -> None:
    # Given a link whose setpoint was already sent
    transport, clock = FakeTransport(), FakeClock()
    link = SerialLink(lambda: transport, clock=clock.now)
    link.update_setpoint(300)
    assert link.maintain() == lap_proto.encode_setpoint(300)
    # When the next slot arrives without a fresh setpoint
    clock.sleep(0.1)
    # Then a PING heartbeat keeps the 250 ms watchdog fed
    assert link.maintain() == b"<PING*10>\n"


def test_out_of_range_setpoint_rejected_before_the_wire() -> None:
    # Given a link
    transport, clock = FakeTransport(), FakeClock()
    link = SerialLink(lambda: transport, clock=clock.now)
    # When an out-of-range setpoint is submitted
    # Then ValueError is raised and nothing is queued
    with pytest.raises(ValueError, match="12000"):
        link.update_setpoint(12001)
    with pytest.raises(ValueError, match="12000"):
        link.update_setpoint(-12001)
    assert link.maintain() == lap_proto.encode_ping()  # no stale S queued


def test_poll_parses_status_event_and_counts_garbage() -> None:
    # Given inbound bytes: a garbage run, then conformance vectors V3 and V8
    transport, clock = FakeTransport(), FakeClock()
    transport.inbound += b"\x00\xffGARBAGE<A,1,300,0*5F>\n<EVT,3,1500*70>\n"
    link = SerialLink(lambda: transport, clock=clock.now)
    link.maintain()  # connects the transport
    # When polled
    frames = link.poll()
    # Then both frames decode and the garbage run is counted exactly once
    assert frames == [
        lap_proto.Status(lap_proto.State.ENGAGED, 300, lap_proto.Fault.NONE),
        lap_proto.Event(3, "1500"),
    ]
    assert link.bad_frames == 1


def test_reconnect_uses_bounded_exponential_backoff() -> None:
    # Given a factory that refuses the first 3 connection attempts
    clock = FakeClock()
    attempts: list[float] = []
    good = FakeTransport()

    def factory() -> FakeTransport:
        attempts.append(clock.t)
        if len(attempts) <= 3:
            raise serial.SerialException("port busy")
        return good

    link = SerialLink(lambda: factory(), clock=clock.now)
    link.update_setpoint(0)
    # When maintain runs on a clock faster than the backoff schedule
    assert link.maintain() is None  # t=0.0: attempt 1 fails, retry at 0.1
    clock.sleep(0.05)
    assert link.maintain() is None  # t=0.05: too early, no new attempt
    clock.sleep(0.05)
    assert link.maintain() is None  # t=0.10: attempt 2 fails, retry at 0.3
    clock.sleep(0.2)
    assert link.maintain() is None  # t=0.30: attempt 3 fails, retry at 0.7
    clock.sleep(0.4)
    # Then the 4th attempt connects and the pending setpoint flows
    assert link.maintain() == lap_proto.encode_setpoint(0)
    assert attempts == pytest.approx([0.0, 0.1, 0.3, 0.7])  # doubling: 0.1, 0.2, 0.4


def test_backoff_is_capped_at_maximum() -> None:
    # Given a link whose port never comes back (backoff max 0.4 s)
    clock = FakeClock()
    attempts: list[float] = []

    def factory() -> FakeTransport:
        attempts.append(clock.t)
        raise serial.SerialException("still down")

    link = SerialLink(
        lambda: factory(), clock=clock.now, backoff_initial_s=0.1, backoff_max_s=0.4
    )
    for _ in range(40):
        link.maintain()
        clock.sleep(0.05)
    # Then retries keep happening but the interval never exceeds the cap
    assert len(attempts) >= 5
    gaps = [b - a for a, b in zip(attempts, attempts[1:])]
    assert all(g <= 0.4 + 0.051 for g in gaps)  # cap + one poll quantum
    assert gaps[-1] >= 0.4 - 0.051  # settled at the cap, still retrying


def test_write_failure_disconnects_then_recovers_with_latest_setpoint() -> None:
    # Given a working link whose transport starts failing writes
    clock = FakeClock()
    first, second = FakeTransport(), FakeTransport()
    transports = [first, second]
    link = SerialLink(lambda: transports.pop(0), clock=clock.now)
    link.update_setpoint(100)
    assert link.maintain() == lap_proto.encode_setpoint(100)
    first.fail_writes = True
    # When the next send hits the failed transport
    clock.sleep(0.1)
    link.update_setpoint(200)
    assert link.maintain() is None
    assert first.closed
    # Then after the backoff the link reconnects and sends the latest setpoint
    clock.sleep(0.1)
    recovered = link.maintain()
    assert recovered == lap_proto.encode_setpoint(200)
    assert bytes(second.written) == recovered

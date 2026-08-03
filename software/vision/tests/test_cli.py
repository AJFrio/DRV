"""CLI tests: replay --synthetic frame stream, 10 Hz rate, GUI guard."""

from __future__ import annotations

from lane_assist import cli
from software.protocol import lap_proto


class FakeClock:
    def __init__(self) -> None:
        self.t = 0.0

    def now(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        self.t += dt


def test_replay_synthetic_emits_valid_setpoints_at_10hz() -> None:
    # Given a replay of 30 synthetic frames with a fake clock and byte sink
    clock = FakeClock()
    buf = bytearray()
    stamps: list[float] = []

    def write(data: bytes) -> None:
        stamps.append(clock.t)
        buf.extend(data)

    # When the CLI replays
    rc = cli.main(
        ["replay", "--synthetic", "--frames", "30"],
        clock=clock.now,
        sleep=clock.sleep,
        write=write,
    )
    # Then it exits 0 and every emitted frame parses as a valid in-range setpoint
    assert rc == 0
    frames = lap_proto.FrameParser().feed(bytes(buf))
    assert len(frames) == 30
    assert all(isinstance(f, lap_proto.Setpoint) for f in frames)
    assert all(-12000 <= f.decideg <= 12000 for f in frames)
    # And the emission rate is 10 Hz +/- 10%
    periods = [b - a for a, b in zip(stamps, stamps[1:])]
    mean_period = sum(periods) / len(periods)
    assert 0.09 <= mean_period <= 0.11


def test_replay_default_sink_is_stdout(capsysbinary) -> None:
    # Given a replay with no injected sink
    clock = FakeClock()
    rc = cli.main(
        ["replay", "--synthetic", "--frames", "3"],
        clock=clock.now,
        sleep=clock.sleep,
    )
    # Then the raw LAP frames land on stdout (the Arduino-facing byte stream)
    assert rc == 0
    out = capsysbinary.readouterr().out
    frames = lap_proto.FrameParser().feed(out)
    assert len(frames) == 3
    assert all(isinstance(f, lap_proto.Setpoint) for f in frames)


def test_calibrate_on_headless_box_fails_cleanly(capsys) -> None:
    # Given this headless dev box (opencv-python-headless: no GUI support)
    # When calibrate is invoked
    rc = cli.main(["calibrate", "--synthetic"])
    # Then it refuses cleanly, pointing at the Pi-side opencv-python swap
    assert rc == 2
    assert "opencv-python" in capsys.readouterr().err.lower()


def test_cli_module_import_never_opens_a_gui() -> None:
    # Given a fresh import of the CLI module (what CI does)
    import importlib

    import lane_assist.cli

    # When the module is (re)imported
    importlib.reload(lane_assist.cli)
    # Then no window is created and no exception escapes — GUI calls live only
    # inside the calibrate code path, guarded by try/except cv2.error.

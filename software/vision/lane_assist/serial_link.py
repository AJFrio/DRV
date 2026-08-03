"""Paced LAP serial link: 10 Hz setpoints, PING heartbeat, bounded reconnect.

Cadence (locked): ``maintain`` runs a 10 Hz slot loop — each slot emits the
freshest setpoint (``<S,...>``) if ``update_setpoint`` delivered one since the
last send, otherwise a ``<PING>`` heartbeat to hold the Arduino's 250 ms
watchdog. Inbound ``<A,...>``/``<EVT,...>`` bytes are parsed via
``lap_proto.FrameParser``. A dropped port reconnects with bounded exponential
backoff; a setpoint that never reached the wire stays pending across the
reconnect. Tests inject a fake transport + fake clock — no real port is opened.
"""

from __future__ import annotations

import time
from collections.abc import Callable
from typing import Protocol

import serial
from software.protocol import lap_proto

_IO_ERRORS = (serial.SerialException, OSError)


class Transport(Protocol):
    """Duck-type satisfied by both pyserial's Serial and test fakes."""

    def write(self, data: bytes) -> int: ...
    def read(self, size: int = 1) -> bytes: ...
    def close(self) -> None: ...


class SerialLink:
    """One direction-paced LAP link over an injectable byte transport."""

    def __init__(
        self,
        transport_factory: Callable[[], Transport],
        *,
        clock: Callable[[], float] = time.monotonic,
        period_s: float = 0.1,
        backoff_initial_s: float = 0.1,
        backoff_max_s: float = 2.0,
    ) -> None:
        if period_s <= 0:
            raise ValueError(f"period_s must be > 0, got {period_s}")
        if backoff_initial_s <= 0 or backoff_max_s < backoff_initial_s:
            raise ValueError(
                f"need 0 < backoff_initial_s <= backoff_max_s, got "
                f"{backoff_initial_s}/{backoff_max_s}"
            )
        self._factory = transport_factory
        self._clock = clock
        self._period = period_s
        self._backoff_initial = backoff_initial_s
        self._backoff_max = backoff_max_s
        self._backoff = backoff_initial_s
        self._next_retry = 0.0
        self._transport: Transport | None = None
        self._connected = False
        self._last_send = 0.0
        self._latest_decideg = 0
        self._fresh = False
        self._parser = lap_proto.FrameParser()

    @property
    def connected(self) -> bool:
        return self._connected

    @property
    def bad_frames(self) -> int:
        return self._parser.bad_frames

    def update_setpoint(self, decideg: int) -> None:
        """Queue a steering setpoint for the next slot; ValueError if out of range."""
        lap_proto.encode_setpoint(decideg)  # boundary validation per PROTOCOL.md
        self._latest_decideg = decideg
        self._fresh = True

    def maintain(self) -> bytes | None:
        """Service the link: reconnect if down, emit one frame per 10 Hz slot."""
        now = self._clock()
        if not self._connected and not self._try_connect(now):
            return None
        if now - self._last_send < self._period - 1e-9:
            return None
        frame = (
            lap_proto.encode_setpoint(self._latest_decideg)
            if self._fresh
            else lap_proto.encode_ping()
        )
        assert self._transport is not None  # _try_connect guarantees it
        try:
            self._transport.write(frame)
        except _IO_ERRORS:
            self._drop(now)
            return None
        self._last_send = now
        self._fresh = False
        return frame

    def poll(self) -> list[lap_proto.Frame]:
        """Drain inbound bytes; decode any complete <A,...>/<EVT,...> frames."""
        if not self._connected or self._transport is None:
            return []
        try:
            data = self._transport.read(256)
        except _IO_ERRORS:
            self._drop(self._clock())
            return []
        return self._parser.feed(data)

    def close(self) -> None:
        if self._transport is not None:
            self._transport.close()
        self._transport = None
        self._connected = False

    def _try_connect(self, now: float) -> bool:
        if now < self._next_retry:
            return False
        try:
            self._transport = self._factory()
        except _IO_ERRORS:
            self._next_retry = now + self._backoff
            self._backoff = min(self._backoff * 2, self._backoff_max)
            return False
        self._connected = True
        self._backoff = self._backoff_initial
        self._last_send = now - self._period  # first frame goes out immediately
        return True

    def _drop(self, now: float) -> None:
        if self._transport is not None:
            try:
                self._transport.close()
            except _IO_ERRORS:
                pass
        self._transport = None
        self._connected = False
        self._next_retry = now + self._backoff


def pyserial_factory(port: str, baud: int) -> Callable[[], serial.Serial]:
    """Real transport factory for the Pi: non-blocking reads, bounded writes."""

    def make() -> serial.Serial:
        return serial.Serial(port=port, baudrate=baud, timeout=0, write_timeout=1)

    return make

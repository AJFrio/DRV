"""lap_proto — framer/parser for the DRV lane-assist serial link.

Wire contract (authoritative): ``software/protocol/PROTOCOL.md``.

Physical: 115200 8N1 UART, Pi 5 (vision) <-> Arduino Mega (safety supervisor).
Frames: ``<BODY*HH>\\n`` where ``HH`` is the XOR-8 checksum of the body bytes,
formatted as exactly 2 uppercase hex chars on encode.

Pi -> Arduino: ``<S,±ddddd*HH>`` setpoint decideg (±12000), ``<PING*HH>``,
``<RST*HH>``.  Arduino -> Pi: ``<A,state,pos,fault*HH>`` @10 Hz,
``<EVT,code[,info]*HH>``.

The parser is byte-fed and crash-proof: garbage, bad checksums, malformed
bodies and out-of-range setpoints are rejected and counted in
``FrameParser.bad_frames``; valid bytes after an error still decode.
Stdlib only — no third-party dependencies.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
from typing import TypeAlias

__all__ = [
    "MAX_SETPOINT_DECIDEG",
    "Event",
    "Fault",
    "Frame",
    "FrameParser",
    "Ping",
    "Rst",
    "Setpoint",
    "State",
    "Status",
    "compute_checksum",
    "encode_ping",
    "encode_rst",
    "encode_setpoint",
]

#: Absolute setpoint limit in decideg (±120.0 deg), locked by PROTOCOL.md.
MAX_SETPOINT_DECIDEG = 12000

#: Largest accepted message body (the bytes between '<' and '>', including
#: the ``*HH`` checksum trailer). All defined frames are ≤ 19 body bytes;
#: 35 bounds the receive buffer while leaving headroom for EVT info text.
_MAX_FRAME_SPAN = 35

_START = ord("<")
_END = ord(">")
_CR = ord("\r")
_LF = ord("\n")
_HEXDIGITS = frozenset(b"0123456789abcdefABCDEF")


class State(IntEnum):
    """Supervisor state enum (Arduino -> Pi status frame field 1)."""

    DISENGAGED = 0
    ENGAGED = 1
    FAULT = 2
    ESTOP = 3


class Fault(IntEnum):
    """Fault/latch enum (status field 3; also the defined EVT codes)."""

    NONE = 0
    WATCHDOG = 1
    ESTOP = 2
    PROXIMITY = 3
    SOFT_LIMIT = 4
    PROTOCOL = 5
    INTERNAL = 6


@dataclass(frozen=True, slots=True)
class Setpoint:
    """Pi -> Arduino steering setpoint, decideg, range ±12000."""

    decideg: int


@dataclass(frozen=True, slots=True)
class Ping:
    """Pi -> Arduino keepalive; feeds the 250 ms watchdog."""


@dataclass(frozen=True, slots=True)
class Rst:
    """Pi -> Arduino fault-latch reset request (honored only with engage OFF)."""


@dataclass(frozen=True, slots=True)
class Status:
    """Arduino -> Pi 10 Hz status: supervisor state, wheel position, fault."""

    state: State
    pos_decideg: int
    fault: Fault


@dataclass(frozen=True, slots=True)
class Event:
    """Arduino -> Pi asynchronous event; ``info`` is optional free ASCII text."""

    code: int
    info: str | None = None


#: Union of every decodable frame.
Frame: TypeAlias = Setpoint | Ping | Rst | Status | Event


def compute_checksum(body: bytes) -> str:
    """XOR-8 of all body bytes, formatted as 2 uppercase hex chars."""
    value = 0
    for byte in body:
        value ^= byte
    return f"{value:02X}"


def _encode_frame(body: bytes) -> bytes:
    return b"<" + body + b"*" + compute_checksum(body).encode("ascii") + b">\n"


def encode_setpoint(decideg: int) -> bytes:
    """Encode a steering setpoint as ``<S,±ddddd*HH>\\n``.

    The magnitude is always exactly 5 zero-padded digits with a mandatory
    sign. Raises ``ValueError`` outside ±12000 decideg — an out-of-range
    command never reaches the wire.
    """
    if not -MAX_SETPOINT_DECIDEG <= decideg <= MAX_SETPOINT_DECIDEG:
        msg = f"setpoint {decideg} decideg outside ±{MAX_SETPOINT_DECIDEG}"
        raise ValueError(msg)
    return _encode_frame(f"S,{decideg:+06d}".encode("ascii"))


def encode_ping() -> bytes:
    """Encode ``<PING*HH>\\n``."""
    return _encode_frame(b"PING")


def encode_rst() -> bytes:
    """Encode ``<RST*HH>\\n``."""
    return _encode_frame(b"RST")


def _parse_int(raw: bytes, *, sign: str) -> int | None:
    """Parse an ASCII integer field; ``None`` if it violates the field shape.

    ``sign``: ``"required"`` (S setpoint: mandatory +/-), ``"optional"``
    (A pos: Arduino print-style, ``-`` only when negative), ``"forbidden"``
    (enum fields: bare digits).
    """
    match sign:
        case "required":
            if len(raw) < 2 or raw[:1] not in (b"+", b"-") or not raw[1:].isdigit():
                return None
        case "optional":
            digits = raw[1:] if raw[:1] in (b"+", b"-") else raw
            if not digits.isdigit():
                return None
        case "forbidden":
            if not raw.isdigit():
                return None
        case _:
            raise AssertionError(f"unknown sign mode {sign!r}")
    return int(raw)


def _parse_body(body: bytes) -> Frame | None:
    """Decode a checksummed body; ``None`` means malformed/out-of-range."""
    if body == b"PING":
        return Ping()
    if body == b"RST":
        return Rst()
    fields = body.split(b",")
    match fields[0]:
        case b"S" if len(fields) == 2:
            decideg = _parse_int(fields[1], sign="required")
            if decideg is None or not -MAX_SETPOINT_DECIDEG <= decideg <= MAX_SETPOINT_DECIDEG:
                return None
            return Setpoint(decideg)
        case b"A" if len(fields) == 4:
            state = _parse_int(fields[1], sign="forbidden")
            pos = _parse_int(fields[2], sign="optional")
            fault = _parse_int(fields[3], sign="forbidden")
            if state is None or pos is None or fault is None:
                return None
            try:
                return Status(State(state), pos, Fault(fault))
            except ValueError:
                return None  # state/fault outside the locked enums
        case b"EVT" if 2 <= len(fields) <= 3:
            code = _parse_int(fields[1], sign="forbidden")
            if code is None:
                return None
            if len(fields) == 2:
                return Event(code)
            try:
                info = fields[2].decode("ascii")
            except UnicodeDecodeError:
                return None
            return Event(code, info) if info else None
        case _:
            return None


class FrameParser:
    """Byte-fed frame parser for either link direction.

    Feed arbitrary chunks with :meth:`feed`; decoded frames are returned.
    Rejected input (garbage runs, abandoned/oversized frames, bad checksums,
    malformed bodies, out-of-range setpoints) increments :attr:`bad_frames`
    exactly once per rejected unit and never raises.
    """

    def __init__(self) -> None:
        self.bad_frames = 0
        self._span = bytearray()  # bytes seen since the current '<'
        self._in_frame = False
        self._garbage_open = False  # coalesce a contiguous garbage run to 1 count

    def feed(self, data: bytes) -> list[Frame]:
        """Consume a chunk of wire bytes; return any frames completed by it."""
        frames: list[Frame] = []
        for byte in data:
            frame = self._feed_byte(byte)
            if frame is not None:
                frames.append(frame)
        return frames

    def _feed_byte(self, byte: int) -> Frame | None:
        if not self._in_frame:
            if byte == _START:
                self._in_frame = True
                self._garbage_open = False
                self._span.clear()
            elif byte in (_CR, _LF):
                pass  # inter-frame whitespace, incl. the trailing '\n'
            elif not self._garbage_open:
                self._garbage_open = True
                self.bad_frames += 1
            return None
        if byte == _START:  # previous frame never closed: abandon + resync
            self.bad_frames += 1
            self._span.clear()
            return None
        if byte == _END:
            self._in_frame = False
            return self._close_frame(bytes(self._span))
        self._span.append(byte)
        if len(self._span) > _MAX_FRAME_SPAN:  # unterminated runaway: drop it
            self._in_frame = False
            self._garbage_open = True  # tail bytes merge into one garbage count
            self._span.clear()
            self.bad_frames += 1
        return None

    def _close_frame(self, span: bytes) -> Frame | None:
        body, sep, hexpart = span.rpartition(b"*")
        if not sep or len(hexpart) != 2 or any(b not in _HEXDIGITS for b in hexpart):
            self.bad_frames += 1
            return None
        if int(hexpart, 16) != int(compute_checksum(body), 16):
            self.bad_frames += 1
            return None
        frame = _parse_body(body)
        if frame is None:
            self.bad_frames += 1
        return frame

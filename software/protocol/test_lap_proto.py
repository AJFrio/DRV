"""Tests for lap_proto — DRV lane-assist serial protocol framer/parser.

Contract under test: software/protocol/PROTOCOL.md
Frames: ``<BODY*HH>\\n`` where HH = XOR-8 of body bytes, 2 uppercase hex chars.
"""

from __future__ import annotations

import pytest

import lap_proto
from lap_proto import (
    Event,
    Fault,
    FrameParser,
    Ping,
    Rst,
    Setpoint,
    State,
    Status,
)

# ---------------------------------------------------------------------------
# Checksum
# ---------------------------------------------------------------------------


def test_compute_checksum_matches_worked_example() -> None:
    # Given: the documented worked-example body "S,+00300"
    # When: computing the checksum
    # Then: XOR-8 of the body bytes is 0x67, formatted as 2 uppercase hex chars
    assert lap_proto.compute_checksum(b"S,+00300") == "67"


def test_compute_checksum_is_xor8_of_all_body_bytes() -> None:
    # Given: an arbitrary body
    # When: computing the checksum
    # Then: it equals a manual XOR fold of every byte, zero-padded uppercase
    body = b"A,2,-12000,4"
    expected = 0
    for byte in body:
        expected ^= byte
    assert lap_proto.compute_checksum(body) == f"{expected:02X}"


# ---------------------------------------------------------------------------
# Encoders
# ---------------------------------------------------------------------------


def test_encode_setpoint_formats_sign_and_five_zero_padded_digits() -> None:
    # Given: a positive in-range setpoint
    # When: encoding
    # Then: body is "S," + sign + 5 digits, wrapped with checksum and newline
    assert lap_proto.encode_setpoint(300) == b"<S,+00300*67>\n"


def test_encode_setpoint_zero_and_limits() -> None:
    # Given: zero and both range limits (±12000 decideg)
    # When: encoding
    # Then: each produces the exact locked wire format
    assert lap_proto.encode_setpoint(0) == b"<S,+00000*64>\n"
    assert lap_proto.encode_setpoint(12000) == b"<S,+12000*67>\n"
    assert lap_proto.encode_setpoint(-12000) == b"<S,-12000*61>\n"


@pytest.mark.parametrize("decideg", [12001, -12001, 99999, -99999])
def test_encode_setpoint_out_of_range_raises(decideg: int) -> None:
    # Given: a setpoint outside ±12000 decideg
    # When: encoding
    # Then: ValueError — the invalid command never reaches the wire
    with pytest.raises(ValueError, match="12000"):
        lap_proto.encode_setpoint(decideg)


def test_encode_ping() -> None:
    # Given/When/Then: PING frame matches the locked grammar
    assert lap_proto.encode_ping() == b"<PING*10>\n"


def test_encode_rst() -> None:
    # Given/When/Then: RST frame matches the locked grammar
    assert lap_proto.encode_rst() == b"<RST*55>\n"


# ---------------------------------------------------------------------------
# Round-trips: Pi -> Arduino direction
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("decideg", [0, 1, -1, 300, -300, 12000, -12000])
def test_setpoint_round_trip(decideg: int) -> None:
    # Given: a freshly encoded setpoint frame
    # When: feeding the wire bytes into the parser
    # Then: exactly one Setpoint with the original value comes out, no bad frames
    parser = FrameParser()
    frames = parser.feed(lap_proto.encode_setpoint(decideg))
    assert frames == [Setpoint(decideg)]
    assert parser.bad_frames == 0


def test_ping_and_rst_round_trip() -> None:
    # Given: encoded PING and RST frames concatenated on the wire
    # When: feeding both in one call
    # Then: both decode in order
    parser = FrameParser()
    frames = parser.feed(lap_proto.encode_ping() + lap_proto.encode_rst())
    assert frames == [Ping(), Rst()]
    assert parser.bad_frames == 0


# ---------------------------------------------------------------------------
# Decode: Arduino -> Pi direction
# ---------------------------------------------------------------------------


def test_parse_status_frame() -> None:
    # Given: a valid 10 Hz status frame (ENGAGED, pos=300 decideg, no fault)
    # When: parsed
    # Then: a typed Status with enum state/fault comes out
    parser = FrameParser()
    frames = parser.feed(b"<A,1,300,0*5F>\n")
    assert frames == [Status(State.ENGAGED, 300, Fault.NONE)]
    assert parser.bad_frames == 0


def test_parse_status_frame_negative_position_and_fault() -> None:
    # Given: a status frame reporting FAULT state, negative pos, SOFT_LIMIT
    # When: parsed
    # Then: all fields decode with correct signs and enum values
    parser = FrameParser()
    frames = parser.feed(b"<A,2,-12000,4*75>\n")
    assert frames == [Status(State.FAULT, -12000, Fault.SOFT_LIMIT)]


def test_parse_event_with_info() -> None:
    # Given: an EVT frame carrying a numeric info payload (proximity, 1500 mm)
    # When: parsed
    # Then: Event exposes code as int and info as the raw string
    parser = FrameParser()
    frames = parser.feed(b"<EVT,3,1500*70>\n")
    assert frames == [Event(3, "1500")]


def test_parse_event_without_info() -> None:
    # Given: an EVT frame with no optional info field
    # When: parsed
    # Then: info is None
    parser = FrameParser()
    frames = parser.feed(b"<EVT,1*5A>\n")
    assert frames == [Event(1, None)]


# ---------------------------------------------------------------------------
# Robustness: resync, rejection, counting
# ---------------------------------------------------------------------------


def test_garbage_prefix_resyncs_on_start_byte() -> None:
    # Given: line garbage (incl. non-ASCII bytes) ahead of a valid PING
    # When: fed together
    # Then: the PING still decodes and the garbage run is counted as one bad frame
    parser = FrameParser()
    frames = parser.feed(b"\x00\xffGARBAGE<PING*10>\n")
    assert frames == [Ping()]
    assert parser.bad_frames == 1


def test_bad_checksum_rejected_and_counted() -> None:
    # Given: a well-formed setpoint frame whose checksum digit is wrong
    # When: parsed
    # Then: no frame is emitted, bad_frames increments, parser keeps working
    parser = FrameParser()
    assert parser.feed(b"<S,+00300*66>\n") == []  # correct would be 67
    assert parser.bad_frames == 1
    assert parser.feed(lap_proto.encode_ping()) == [Ping()]
    assert parser.bad_frames == 1


def test_out_of_range_setpoint_rejected_at_parse_level() -> None:
    # Given: a setpoint frame with a VALID checksum but |decideg| > 12000
    # When: parsed
    # Then: rejected and counted — range is enforced even with good checksum
    parser = FrameParser()
    assert parser.feed(b"<S,+12001*66>\n") == []
    assert parser.bad_frames == 1


@pytest.mark.parametrize(
    "raw",
    [
        b"<S,+00300>\n",  # missing *HH
        b"<S,+00300*6>\n",  # 1 hex char
        b"<S,+00300*671>\n",  # 3 hex chars
        b"<S,+00300*GG>\n",  # non-hex
        b"<S,+00300*67",  # never closed (followed by next frame start)
        b"<X,1*HH>\n",  # unknown message type
        b"<A,1,300*HH>\n",  # status missing a field
        b"<A,1,300,0,9*HH>\n",  # status with an extra field
        b"<S,300*HH>\n",  # setpoint without mandatory sign
        b"<S,+12a5*HH>\n",  # non-numeric setpoint
        b"<A,9,300,0*HH>\n",  # state out of enum range
        b"<EVT,*HH>\n",  # event missing code
    ],
)
def test_malformed_frames_rejected_and_counted(raw: bytes) -> None:
    # Given: a malformed frame (structurally broken body or field)
    # When: parsed
    # Then: no frame emitted, exactly one bad frame counted, parser survives

    def fixup(frame: bytes) -> bytes:
        # keep bodies honest: recompute checksum for the HH placeholders
        if b"*HH" not in frame:
            return frame
        body = frame[1 : frame.index(b"*")]
        return (
            b"<" + body + b"*" + lap_proto.compute_checksum(body).encode() + b">\n"
        )

    parser = FrameParser()
    payload = fixup(raw)
    if raw == b"<S,+00300*67":
        payload = raw + lap_proto.encode_ping()  # abandoned frame then valid one
        assert parser.feed(payload) == [Ping()]
    else:
        assert parser.feed(payload) == []
    assert parser.bad_frames == 1


def test_abandoned_partial_frame_counts_once_then_resyncs() -> None:
    # Given: an unterminated frame immediately followed by a new '<'
    # When: parsed
    # Then: the partial frame is dropped (counted once), the new frame decodes
    parser = FrameParser()
    frames = parser.feed(b"<S,+0030<PING*10>\n")
    assert frames == [Ping()]
    assert parser.bad_frames == 1


# ---------------------------------------------------------------------------
# Byte-fed behaviour
# ---------------------------------------------------------------------------


def test_partial_byte_feeding_one_byte_at_a_time() -> None:
    # Given: a valid setpoint frame
    # When: fed literally one byte at a time
    # Then: nothing is emitted early; the frame completes exactly once
    wire = lap_proto.encode_setpoint(-300)
    parser = FrameParser()
    out = []
    for i in range(len(wire)):
        out.extend(parser.feed(wire[i : i + 1]))
    assert out == [Setpoint(-300)]
    assert parser.bad_frames == 0


def test_frame_split_across_feeds_mid_checksum() -> None:
    # Given: a status frame split across two feeds inside the checksum
    # When: both halves are fed
    # Then: the frame decodes only after the second half
    parser = FrameParser()
    assert parser.feed(b"<A,1,300,0*5") == []
    assert parser.feed(b"F>\n") == [Status(State.ENGAGED, 300, Fault.NONE)]


def test_multiple_frames_and_interframe_whitespace_in_one_feed() -> None:
    # Given: three frames with \r\n clutter between them in a single buffer
    # When: fed at once
    # Then: all decode in order; whitespace is not counted as garbage
    parser = FrameParser()
    frames = parser.feed(b"<PING*10>\n\r\n<RST*55>\n<S,+00000*64>\n")
    assert frames == [Ping(), Rst(), Setpoint(0)]
    assert parser.bad_frames == 0


# ---------------------------------------------------------------------------
# Conformance vectors (PROTOCOL.md §8 — replayed verbatim into Wokwi in T9)
# ---------------------------------------------------------------------------

VALID_VECTORS = [
    # (raw wire bytes, expected decoded frame)
    (b"<S,+00300*67>\n", Setpoint(300)),  # V1 valid setpoint
    (b"<PING*10>\n", Ping()),  # V2 valid PING
    (b"<A,1,300,0*5F>\n", Status(State.ENGAGED, 300, Fault.NONE)),  # V3 status
    (b"<RST*55>\n", Rst()),  # V7 valid RST
    (b"<EVT,3,1500*70>\n", Event(3, "1500")),  # V8 event with info
]


@pytest.mark.parametrize(("raw", "expected"), VALID_VECTORS)
def test_conformance_vectors_valid(raw: bytes, expected: object) -> None:
    # Given: a documented conformance vector from PROTOCOL.md §8
    # When: fed to a fresh parser
    # Then: it decodes to exactly the documented fields, zero bad frames
    parser = FrameParser()
    assert parser.feed(raw) == [expected]
    assert parser.bad_frames == 0


def test_conformance_vector_v4_bad_checksum() -> None:
    # Given: V4 — setpoint body with a deliberately wrong checksum (00, true=67)
    # When: parsed
    # Then: rejected, counted, nothing emitted
    parser = FrameParser()
    assert parser.feed(b"<S,+00300*00>\n") == []
    assert parser.bad_frames == 1


def test_conformance_vector_v5_garbage_prefix_resync() -> None:
    # Given: V5 — garbage bytes then a valid PING
    # When: parsed
    # Then: resync on '<', PING decodes, garbage run counted once
    parser = FrameParser()
    assert parser.feed(b"\x00\xffGARBAGE<PING*10>\n") == [Ping()]
    assert parser.bad_frames == 1


def test_conformance_vector_v6_out_of_range_setpoint() -> None:
    # Given: V6 — +12001 decideg with a CORRECT checksum
    # When: parsed
    # Then: rejected on range grounds, counted, nothing emitted
    parser = FrameParser()
    assert parser.feed(b"<S,+12001*66>\n") == []
    assert parser.bad_frames == 1

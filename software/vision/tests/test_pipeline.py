"""Pipeline tests: synthetic frames -> lane-center error -> decideg setpoints.

Contract S5 tolerances: straight |err| <= 6 px, curved |err| <= 15 px, sign
correct on both sides. Locked math: decideg = clamp(15 * err_px, +/-12000);
positive error (lane center RIGHT of image center) -> positive command.
"""

from __future__ import annotations

import synth
from lane_assist.pipeline import LanePipeline, PipelineResult, command_decideg

GAIN = 15  # locked default, decideg per px
PX_TOL_STRAIGHT = 6.0
PX_TOL_CURVED = 15.0


def _settled(pipe: LanePipeline, frame, n: int = 8) -> PipelineResult:
    """Process the same frame until the window-5 smoother has converged."""
    result = None
    for _ in range(n):
        result = pipe.process(frame)
    assert result is not None, "pipeline dropped a clean synthetic lane"
    return result


def test_straight_centered_lane_error_within_6px(pipe: LanePipeline) -> None:
    # Given a straight lane centered in the image
    result = _settled(pipe, synth.lane_frame())
    # Then the measured center error is ~0 and the command ~0 decideg
    assert abs(result.raw_err_px) <= PX_TOL_STRAIGHT
    assert abs(result.decideg) <= int(GAIN * PX_TOL_STRAIGHT)


def test_lane_offset_right_gives_positive_error_and_command(
    pipe: LanePipeline,
) -> None:
    # Given the lane shifted +40 px right of image center
    result = _settled(pipe, synth.lane_frame(offset_px=40.0))
    # Then error is +40 +/- 6 px and the command is positive, ~+600 decideg
    assert 40.0 - PX_TOL_STRAIGHT <= result.err_px <= 40.0 + PX_TOL_STRAIGHT
    assert result.decideg > 0
    assert abs(result.decideg - GAIN * 40) <= int(GAIN * PX_TOL_STRAIGHT)


def test_lane_offset_left_gives_negative_error_and_command(
    pipe: LanePipeline,
) -> None:
    # Given the lane shifted -40 px left of image center
    result = _settled(pipe, synth.lane_frame(offset_px=-40.0))
    # Then error is -40 +/- 6 px and the command is negative, ~-600 decideg
    assert -40.0 - PX_TOL_STRAIGHT <= result.err_px <= -40.0 + PX_TOL_STRAIGHT
    assert result.decideg < 0
    assert abs(result.decideg + GAIN * 40) <= int(GAIN * PX_TOL_STRAIGHT)


def test_sign_convention_lane_right_of_image_center_steers_right(
    pipe: LanePipeline,
) -> None:
    # SIGN CONVENTION (locked): lane center RIGHT of image center => positive
    # error => positive (rightward) steering command.
    result = _settled(pipe, synth.lane_frame(offset_px=25.0))
    assert result.raw_err_px > 0
    assert result.decideg > 0
    result_left = _settled(pipe, synth.lane_frame(offset_px=-25.0))
    assert result_left.raw_err_px < 0
    assert result_left.decideg < 0


def test_curved_lane_error_within_15px(pipe: LanePipeline) -> None:
    # Given a gently curving lane (40 px of center shift at the far end)
    result = _settled(pipe, synth.lane_frame(curve_px=40.0))
    # Then the error at the lookahead row matches the analytic oracle <= 15 px
    expected = float(synth.center_at(result.y_lookahead, curve_px=40.0) - synth.WIDTH / 2)
    assert abs(result.raw_err_px - expected) <= PX_TOL_CURVED
    assert result.decideg > 0  # lane center curves to the right


def test_dropout_holds_last_good_then_recovers(pipe: LanePipeline) -> None:
    # Given a 3-frame right-line dropout within max_hold_frames (3)
    results = [
        pipe.process(f)
        for f in synth.dropout_frames(total=12, drop_start=4, drop_len=3, offset_px=30.0)
    ]
    # Then every frame still yields an output (no crash, no gap in the stream)
    assert all(r is not None for r in results)
    assert not results[3].held  # last genuinely measured frame
    # And the dropout frames hold the last good command, flagged held
    assert all(r.held for r in results[4:7])
    assert results[4].decideg == results[3].decideg
    # And detection recovers once the line returns
    assert not results[7].held
    assert abs(results[7].raw_err_px - 30.0) <= PX_TOL_STRAIGHT


def test_long_dropout_returns_none_after_hold_budget(pipe: LanePipeline) -> None:
    # Given an 8-frame dropout exceeding the 3-frame hold budget
    results = [
        pipe.process(f)
        for f in synth.dropout_frames(total=10, drop_start=2, drop_len=8)
    ]
    # Then misses 1..3 are held and subsequent misses emit nothing
    assert results[2].held and results[4].held
    assert results[5] is None
    assert results[9] is None


def test_command_decideg_clamps_rounds_and_keeps_sign() -> None:
    # Given the locked angle math decideg = clamp(gain * err_px, +/-clamp)
    # Then clamping, rounding and sign behave exactly
    assert command_decideg(1000.0, GAIN, 12000) == 12000
    assert command_decideg(-1000.0, GAIN, 12000) == -12000
    assert command_decideg(10.0, GAIN, 12000) == 150
    assert command_decideg(-10.0, GAIN, 12000) == -150
    assert command_decideg(0.0, GAIN, 12000) == 0

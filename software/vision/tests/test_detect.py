"""Unit tests for the CV primitives in lane_assist.detect (synthetic images)."""

from __future__ import annotations

import numpy as np
import synth
from lane_assist import detect
from lane_assist.config import VisionConfig


def test_detect_edges_finds_both_lane_lines(cfg: VisionConfig) -> None:
    # Given a clean centered synthetic lane frame
    frame = synth.lane_frame()
    # When edges are detected and Hough segments classified
    edges = detect.detect_edges(frame, cfg)
    segments = detect.find_segments(edges, cfg.hough)
    left, right = detect.split_left_right(segments, cfg.slope_min, cfg.width / 2)
    # Then both sides produce usable segments
    assert edges.dtype == np.uint8
    assert left, "expected left-side segments on a centered lane"
    assert right, "expected right-side segments on a centered lane"


def test_slope_filter_rejects_near_horizontal() -> None:
    # Given a near-horizontal segment (slope ~0.05) and a steep left-ish one
    horizontal = detect.Segment(100, 300, 300, 310)
    steep_left = detect.Segment(100, 300, 160, 100)
    # When classified with slope_min 0.5
    left, right = detect.split_left_right([horizontal, steep_left], 0.5, 320.0)
    # Then only the steep segment survives, on the left
    assert left == [steep_left]
    assert right == []


def test_split_left_right_by_slope_sign() -> None:
    # Given segments matching the two sides of a lane (y grows downward)
    left_seg = detect.Segment(160, 456, 260, 264)  # dy/dx = -1.92
    right_seg = detect.Segment(480, 456, 380, 264)  # dy/dx = +1.92
    # When classified
    left, right = detect.split_left_right([left_seg, right_seg], 0.5, 320.0)
    # Then negative slope is the LEFT line, positive slope the RIGHT line
    assert left == [left_seg]
    assert right == [right_seg]


def test_vertical_segment_falls_back_to_position() -> None:
    # Given a perfectly vertical segment (slope sign undefined) left of center
    vertical = detect.Segment(100, 400, 100, 200)
    # When classified
    left, right = detect.split_left_right([vertical], 0.5, 320.0)
    # Then it is assigned by position relative to the image center
    assert left == [vertical]
    assert right == []


def test_fit_recovers_known_line_position_at_lookahead() -> None:
    # Given segments sampled from the analytic left line of the centered lane
    ys = np.arange(synth.Y_TOP, synth.Y_BOTTOM + 1, 2, dtype=np.float64)
    xs = synth.center_at(ys) - synth.half_width_at(ys)
    segments = [
        detect.Segment(xs[i], ys[i], xs[i + 1], ys[i + 1])
        for i in range(len(ys) - 1)
    ]
    # When a degree-1 x=f(y) line is fitted
    coeffs = detect.fit_x_of_y(segments, degree=1)
    assert coeffs is not None
    # Then it recovers the known line position at the lookahead row within 3 px
    y_look = 288.0
    expected = float(synth.center_at(y_look) - synth.half_width_at(y_look))
    assert abs(detect.x_at(coeffs, y_look) - expected) <= 3.0


def test_fit_returns_none_without_enough_points() -> None:
    # Given zero segments
    # When a fit is attempted
    # Then no coefficients come back (caller treats the side as missing)
    assert detect.fit_x_of_y([], degree=1) is None

"""LanePipeline: camera frame -> steering setpoint (decideg).

SIGN CONVENTION (locked, tested in test_pipeline.py):
    err_px = lane_center_x - image_center_x        at the lookahead row
A POSITIVE error means the lane center is to the RIGHT of the image center
and yields a POSITIVE (rightward) steering command:
    decideg = clamp(gain_px * err_px, +/- clamp_decideg)
Locked defaults: gain_px 15 decideg/px, clamp ±12000 decideg.

On detection dropouts (a side line missing) the last good output is HELD for
up to ``max_hold_frames`` frames (flagged ``held``); beyond the hold budget
``process`` returns None and the caller falls back to PING heartbeats — a
stale steering command is never emitted past the hold window.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np
from lane_assist.config import VisionConfig
from lane_assist.detect import detect_edges, find_segments, fit_x_of_y, split_left_right, x_at
from lane_assist.homography import Homography
from lane_assist.smoothing import RollingSmoother


@dataclass(frozen=True, slots=True)
class PipelineResult:
    """One vision tick: the clamped command and the evidence behind it."""

    decideg: int
    err_px: float  # smoothed error that produced decideg
    raw_err_px: float  # unsmoothed measurement this frame
    y_lookahead: int
    left_ok: bool
    right_ok: bool
    held: bool  # True = stale output held across a detection dropout


def command_decideg(err_px: float, gain_px: float, clamp_decideg: int) -> int:
    """Locked angle math: decideg = clamp(gain_px * err_px, +/-clamp_decideg)."""
    return int(max(-clamp_decideg, min(clamp_decideg, round(gain_px * err_px))))


class LanePipeline:
    """Stateful per-camera pipeline (smoother + dropout hold live here)."""

    def __init__(self, cfg: VisionConfig) -> None:
        self._cfg = cfg
        self._smoother = RollingSmoother(cfg.smoothing_window)
        self._ipm = (
            Homography(cfg.homography.src, cfg.homography.dst)
            if cfg.homography.enabled
            else None
        )
        self._misses = 0
        self._last: PipelineResult | None = None

    def reset(self) -> None:
        self._smoother.reset()
        self._misses = 0
        self._last = None

    def process(self, frame: np.ndarray) -> PipelineResult | None:
        """Run one frame; None when detection is lost past the hold budget."""
        cfg = self._cfg
        edges = detect_edges(frame, cfg)
        if self._ipm is not None:
            edges = self._ipm.warp(edges)
        segments = find_segments(edges, cfg.hough)
        center_x = cfg.width / 2
        left_segs, right_segs = split_left_right(segments, cfg.slope_min, center_x)
        degree = 2 if self._ipm is not None else 1
        left_fit = fit_x_of_y(left_segs, degree) if left_segs else None
        right_fit = fit_x_of_y(right_segs, degree) if right_segs else None
        if left_fit is None or right_fit is None:
            self._misses += 1
            if self._last is not None and self._misses <= cfg.max_hold_frames:
                return replace(self._last, held=True)
            return None
        self._misses = 0
        y = cfg.lookahead_row
        lane_center = (x_at(left_fit, y) + x_at(right_fit, y)) / 2
        raw_err = lane_center - center_x
        smoothed = self._smoother.update(raw_err)
        result = PipelineResult(
            decideg=command_decideg(smoothed, cfg.gain_px, cfg.clamp_decideg),
            err_px=smoothed,
            raw_err_px=raw_err,
            y_lookahead=y,
            left_ok=True,
            right_ok=True,
            held=False,
        )
        self._last = result
        return result

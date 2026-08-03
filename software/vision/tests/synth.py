"""Synthetic 640x480 lane frames with analytic ground truth — no real footage.

Geometry: a perspective-tapered lane whose half-width shrinks linearly from
``HALF_BOTTOM`` px at ``Y_BOTTOM`` to ``HALF_TOP`` px at ``Y_TOP``. The lane
CENTER may be shifted by a constant ``offset_px`` and/or curve quadratically
toward the top of the frame (``curve_px`` extra shift at ``Y_TOP``):

    center(y) = WIDTH/2 + offset_px + curve_px * t(y)^2
    t(y)      = (Y_BOTTOM - y) / (Y_BOTTOM - Y_TOP)   in [0, 1]

``center_at`` is the test oracle: expected errors are derived from the KNOWN
input geometry, never from the detector's own output.
"""

from __future__ import annotations

from collections.abc import Iterator

import cv2
import numpy as np

WIDTH = 640
HEIGHT = 480
Y_TOP = int(HEIGHT * 0.55)  # 264 — farthest visible lane row
Y_BOTTOM = int(HEIGHT * 0.95)  # 456 — nearest lane row
HALF_TOP = 60
HALF_BOTTOM = 160
LINE_THICKNESS = 6


def _t(y: float | np.ndarray) -> float | np.ndarray:
    """Normalized depth: 0 at Y_BOTTOM, 1 at Y_TOP."""
    return (Y_BOTTOM - y) / (Y_BOTTOM - Y_TOP)


def half_width_at(y: float | np.ndarray) -> float | np.ndarray:
    """Lane half-width (px) at image row ``y``."""
    return HALF_BOTTOM + _t(y) * (HALF_TOP - HALF_BOTTOM)


def center_at(
    y: float | np.ndarray, offset_px: float = 0.0, curve_px: float = 0.0
) -> float | np.ndarray:
    """Analytic lane-center x (px) at image row ``y`` — the ground-truth oracle."""
    return WIDTH / 2 + offset_px + curve_px * _t(y) ** 2


def lane_frame(
    offset_px: float = 0.0,
    curve_px: float = 0.0,
    *,
    draw_left: bool = True,
    draw_right: bool = True,
) -> np.ndarray:
    """Render one BGR frame of the synthetic lane (white lines on black)."""
    frame = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
    ys = np.arange(Y_TOP, Y_BOTTOM + 1, 2, dtype=np.float64)
    for sign, draw in ((-1, draw_left), (1, draw_right)):
        if not draw:
            continue
        xs = center_at(ys, offset_px, curve_px) + sign * half_width_at(ys)
        pts = np.column_stack([xs, ys]).round().astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(
            frame,
            [pts],
            isClosed=False,
            color=(255, 255, 255),
            thickness=LINE_THICKNESS,
            lineType=cv2.LINE_AA,
        )
    return frame


def dropout_frames(
    *,
    total: int = 12,
    drop_start: int = 4,
    drop_len: int = 3,
    drop_side: str = "right",
    offset_px: float = 0.0,
) -> Iterator[np.ndarray]:
    """Yield ``total`` frames; one side vanishes for [drop_start, drop_start+drop_len)."""
    for i in range(total):
        missing = drop_start <= i < drop_start + drop_len
        yield lane_frame(
            offset_px,
            draw_left=not (missing and drop_side == "left"),
            draw_right=not (missing and drop_side == "right"),
        )

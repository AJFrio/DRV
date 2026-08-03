"""Classical-CV lane primitives: ROI -> gray -> blur -> Canny -> Hough -> fits.

Image coordinates: origin top-left, x grows right, Y GROWS DOWN. A left lane
line runs bottom-left -> top-center, so its dy/dx slope is NEGATIVE; a right
line's slope is POSITIVE. Lane fits are x = f(y) (lines are near-vertical),
evaluated at the configured lookahead row.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np
from lane_assist.config import HoughConfig, VisionConfig


@dataclass(frozen=True, slots=True)
class Segment:
    """One Hough segment in image coordinates."""

    x1: float
    y1: float
    x2: float
    y2: float

    @property
    def length(self) -> float:
        return math.hypot(self.x2 - self.x1, self.y2 - self.y1)

    @property
    def slope(self) -> float | None:
        """dy/dx; None when exactly vertical (sign undefined)."""
        dx = self.x2 - self.x1
        if dx == 0:
            return None
        return (self.y2 - self.y1) / dx


def roi_mask(shape: tuple[int, ...], roi: tuple[tuple[int, int], ...]) -> np.ndarray:
    """Filled white polygon (255) of the ROI on a black mask."""
    mask = np.zeros(shape[:2], dtype=np.uint8)
    cv2.fillPoly(mask, [np.asarray(roi, dtype=np.int32)], 255)
    return mask


def detect_edges(frame: np.ndarray, cfg: VisionConfig) -> np.ndarray:
    """ROI-masked Canny edge map of a BGR frame.

    The ROI is applied before the blur/Canny (locked pipeline order) and the
    Canny output is masked again with a slightly eroded ROI: masking first
    creates artificial bright edges exactly on the mask boundary, and the
    eroded second pass removes them without touching real lane pixels.
    """
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    mask = roi_mask(gray.shape, cfg.roi)
    masked = cv2.bitwise_and(gray, mask)
    blurred = cv2.GaussianBlur(masked, (cfg.blur_ksize, cfg.blur_ksize), 0)
    edges = cv2.Canny(blurred, cfg.canny_low, cfg.canny_high)
    keep = cv2.erode(mask, np.ones((3, 3), dtype=np.uint8))
    return cv2.bitwise_and(edges, keep)


def find_segments(edges: np.ndarray, hough: HoughConfig) -> list[Segment]:
    """Probabilistic Hough segments of an edge map (empty list when none)."""
    lines = cv2.HoughLinesP(
        edges,
        hough.rho,
        hough.theta_rad,
        hough.threshold,
        minLineLength=hough.min_line_length,
        maxLineGap=hough.max_line_gap,
    )
    if lines is None:
        return []
    return [
        Segment(float(x1), float(y1), float(x2), float(y2))
        for x1, y1, x2, y2 in lines.reshape(-1, 4)
    ]


def split_left_right(
    segments: list[Segment], slope_min: float, center_x: float
) -> tuple[list[Segment], list[Segment]]:
    """Classify segments into (left, right) lane-line candidates.

    By slope sign (y-down image coords): negative slope = LEFT line, positive
    = RIGHT line. |slope| below ``slope_min`` is near-horizontal noise and is
    rejected. Exactly vertical segments have no slope sign and fall back to
    their x position relative to the image center.
    """
    left: list[Segment] = []
    right: list[Segment] = []
    for seg in segments:
        slope = seg.slope
        if slope is None:
            (left if (seg.x1 + seg.x2) / 2 < center_x else right).append(seg)
        elif abs(slope) < slope_min:
            continue
        elif slope < 0:
            left.append(seg)
        else:
            right.append(seg)
    return left, right


def fit_x_of_y(segments: list[Segment], degree: int = 1) -> np.ndarray | None:
    """Least-squares x = f(y) polynomial through segment endpoints.

    Endpoints are weighted by segment length so long, reliable lines dominate
    short noise segments. Returns polyfit coefficients (highest degree first),
    or None when there are not enough points for the requested degree.
    """
    if 2 * len(segments) < degree + 1:
        return None
    xs = np.array([p for seg in segments for p in (seg.x1, seg.x2)])
    ys = np.array([p for seg in segments for p in (seg.y1, seg.y2)])
    weights = np.array([seg.length for seg in segments for _ in (0, 1)])
    return np.polyfit(ys, xs, degree, w=weights)


def x_at(coeffs: np.ndarray, y: float) -> float:
    """Evaluate a fitted x = f(y) polynomial at image row ``y``."""
    return float(np.polyval(coeffs, y))

"""Optional bird's-eye inverse perspective mapping (disabled by default).

When enabled in config, the edge map is warped with the 4-point perspective
transform before Hough, and the pipeline fits degree-2 polynomials in the
warped frame (gentle arcs become fittable curves instead of chords).
"""

from __future__ import annotations

import cv2
import numpy as np


class Homography:
    """4-point IPM transform between the camera frame and the bird's-eye frame."""

    def __init__(self, src: tuple[tuple[float, float], ...], dst: tuple[tuple[float, float], ...]) -> None:
        if len(src) != 4 or len(dst) != 4:
            msg = f"homography needs exactly 4 src and 4 dst points, got {len(src)}/{len(dst)}"
            raise ValueError(msg)
        self._matrix = cv2.getPerspectiveTransform(
            np.asarray(src, dtype=np.float32), np.asarray(dst, dtype=np.float32)
        )

    @property
    def matrix(self) -> np.ndarray:
        """The 3x3 perspective transform (src -> dst)."""
        return self._matrix

    def warp(self, image: np.ndarray) -> np.ndarray:
        """Warp an image into bird's-eye view, keeping the input dimensions."""
        return cv2.warpPerspective(image, self._matrix, (image.shape[1], image.shape[0]))

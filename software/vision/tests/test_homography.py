"""Homography tests: synthetic trapezoid -> rectangle bird's-eye mapping."""

from __future__ import annotations

import cv2
import numpy as np
import synth
import yaml
from lane_assist.config import DEFAULT_CONFIG_PATH, VisionConfig, load_config
from lane_assist.homography import Homography
from lane_assist.pipeline import LanePipeline


def _ipm_cfg() -> VisionConfig:
    """Default YAML with homography flipped on (points ship in the file)."""
    raw = yaml.safe_load(DEFAULT_CONFIG_PATH.read_text())
    raw["homography"]["enabled"] = True
    return VisionConfig.from_mapping(raw)


def test_src_points_map_onto_dst_rectangle() -> None:
    # Given the configured trapezoid -> rectangle mapping
    cfg = load_config(DEFAULT_CONFIG_PATH)
    homography = Homography(cfg.homography.src, cfg.homography.dst)
    src = np.asarray(cfg.homography.src, dtype=np.float64).reshape(-1, 1, 2)
    # When the source corners are pushed through the matrix
    mapped = cv2.perspectiveTransform(src, homography.matrix).reshape(-1, 2)
    # Then they land on the destination rectangle corners within 1.5 px
    dst = np.asarray(cfg.homography.dst, dtype=np.float64)
    assert np.allclose(mapped, dst, atol=1.5)


def test_warped_trapezoid_fills_rectangle() -> None:
    # Given a filled white trapezoid equal to the src quad (vertices reordered
    # BL, BR, TR, TL so the polygon walks the perimeter instead of bow-tying)
    cfg = load_config(DEFAULT_CONFIG_PATH)
    image = np.zeros((cfg.height, cfg.width), dtype=np.uint8)
    src = np.asarray(cfg.homography.src, dtype=np.int32)
    quad = np.array([src[0], src[1], src[3], src[2]], dtype=np.int32)
    cv2.fillPoly(image, [quad], 255)
    # When warped to bird's-eye
    warped = Homography(cfg.homography.src, cfg.homography.dst).warp(image)
    dst = np.asarray(cfg.homography.dst)
    x0, y0 = dst.min(axis=0).astype(int)
    x1, y1 = dst.max(axis=0).astype(int)
    # Then the rectangle interior is bright and a margin outside it stays dark
    inner = warped[y0 + 10 : y1 - 10, x0 + 10 : x1 - 10]
    assert float(inner.mean()) > 200.0
    assert int(warped[y0 + 20 : y1 - 20, : x0 - 30].max()) == 0


def test_pipeline_with_homography_detects_centered_lane() -> None:
    # Given a homography-enabled pipeline (poly2 fits in bird's-eye space)
    pipe = LanePipeline(_ipm_cfg())
    result = None
    for _ in range(8):
        result = pipe.process(synth.lane_frame())
    # Then the centered lane still measures ~0 error through the warp
    assert result is not None
    assert abs(result.err_px) <= 15.0

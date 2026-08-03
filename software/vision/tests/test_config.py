"""Config tests: default YAML loads; malformed configs fail with clear errors."""

from __future__ import annotations

from typing import Any

import pytest
from lane_assist.config import (
    DEFAULT_CONFIG_PATH,
    ConfigError,
    VisionConfig,
    load_config,
)


def test_default_yaml_loads_with_locked_constants() -> None:
    # Given the shipped configs/default.yaml
    cfg = load_config(DEFAULT_CONFIG_PATH)
    # Then the locked plan constants are exactly what the pipeline will use
    assert (cfg.width, cfg.height) == (640, 480)
    assert cfg.gain_px == 15
    assert cfg.clamp_decideg == 12000
    assert cfg.smoothing_window == 5
    assert cfg.serial.baud == 115200
    assert cfg.lookahead == 0.6
    assert cfg.lookahead_row == 288
    assert len(cfg.roi) >= 3
    assert cfg.homography.enabled is False


def test_partial_mapping_falls_back_to_defaults() -> None:
    # Given a mapping overriding only one key
    cfg = VisionConfig.from_mapping({"gain_px": 20})
    # Then everything else is the default
    assert cfg.gain_px == 20
    assert cfg.clamp_decideg == 12000
    assert cfg.serial.baud == 115200


def _bad(mapping: Any, match: str) -> None:
    with pytest.raises(ConfigError, match=match):
        VisionConfig.from_mapping(mapping)


def test_rejects_non_mapping_root() -> None:
    _bad([1, 2, 3], "mapping")


def test_rejects_unknown_key() -> None:
    _bad({"gainx_px": 15}, "unknown")


def test_rejects_canny_low_not_below_high() -> None:
    _bad({"preprocess": {"canny_low": 200, "canny_high": 100}}, "canny")


def test_rejects_roi_with_too_few_points() -> None:
    _bad({"roi": [[0, 0], [10, 10]]}, "roi")


def test_rejects_roi_point_outside_image() -> None:
    _bad({"roi": [[0, 264], [700, 264], [700, 479], [0, 479]]}, "roi")


def test_rejects_lookahead_outside_unit_interval() -> None:
    _bad({"lookahead": 1.5}, "lookahead")


def test_rejects_non_positive_gain() -> None:
    _bad({"gain_px": 0}, "gain_px")


def test_rejects_clamp_above_protocol_maximum() -> None:
    # 12001 decideg could never be encoded by lap_proto — the config must refuse it
    _bad({"clamp_decideg": 13000}, "12000")


def test_rejects_zero_smoothing_window() -> None:
    _bad({"smoothing_window": 0}, "smoothing_window")


def test_rejects_even_blur_kernel() -> None:
    _bad({"preprocess": {"blur_ksize": 4}}, "blur")


def test_rejects_homography_enabled_without_points() -> None:
    _bad({"homography": {"enabled": True}}, "homography")


def test_rejects_bad_serial_baud() -> None:
    _bad({"serial": {"baud": -115200}}, "baud")


def test_load_config_missing_file_is_a_clear_error(tmp_path) -> None:
    with pytest.raises(ConfigError, match="read"):
        load_config(tmp_path / "does-not-exist.yaml")

"""Shared fixtures for the lane_assist vision tests."""

from __future__ import annotations

import pytest

from lane_assist.config import DEFAULT_CONFIG_PATH, VisionConfig, load_config
from lane_assist.pipeline import LanePipeline


@pytest.fixture
def cfg() -> VisionConfig:
    """The shipped default configuration (proves default.yaml parses)."""
    return load_config(DEFAULT_CONFIG_PATH)


@pytest.fixture
def pipe(cfg: VisionConfig) -> LanePipeline:
    """A fresh pipeline per test (smoothing state must not leak across tests)."""
    return LanePipeline(cfg)

"""Smoothing tests: window-5 rolling buffer must cut jitter with bounded lag."""

from __future__ import annotations

import numpy as np
import pytest
from lane_assist.smoothing import RollingSmoother


def test_cold_start_passes_value_through() -> None:
    # Given a fresh smoother
    smoother = RollingSmoother(window=5)
    # When the first sample arrives
    # Then it passes through unchanged (no startup droop in the setpoint stream)
    assert smoother.update(42.0) == 42.0


def test_jitter_std_cut_at_least_half() -> None:
    # Given 400 samples of zero-mean Gaussian jitter (sigma 10 px, fixed seed)
    rng = np.random.default_rng(20260803)
    noise = rng.normal(0.0, 10.0, 400)
    smoother = RollingSmoother(window=5)
    # When smoothed
    smoothed = np.array([smoother.update(v) for v in noise])
    # Then the jitter std drops to at most 50% of raw (warmup excluded)
    raw_std = float(np.std(noise[4:]))
    smoothed_std = float(np.std(smoothed[4:]))
    assert smoothed_std <= 0.5 * raw_std


def test_step_response_lag_within_2_frames() -> None:
    # Given a smoother settled on 0
    smoother = RollingSmoother(window=5)
    for _ in range(10):
        smoother.update(0.0)
    # When the input steps to 100
    outputs = [smoother.update(100.0) for _ in range(5)]
    # Then the output crosses the 50% midpoint within 2 frames of lag
    lag = next(i for i, v in enumerate(outputs) if v >= 50.0)
    assert lag <= 2
    # And converges exactly (no steady-state error)
    assert outputs[-1] == 100.0


def test_window_size_is_respected() -> None:
    # Given a window-3 smoother
    smoother = RollingSmoother(window=3)
    # When fed 0, 9, 0
    assert smoother.update(0.0) == 0.0
    smoother.update(9.0)
    # Then the output is the mean of exactly the last 3 samples
    assert smoother.update(0.0) == 3.0


def test_window_must_be_positive() -> None:
    # Given an invalid window
    # Then construction fails loudly
    with pytest.raises(ValueError, match="window"):
        RollingSmoother(window=0)

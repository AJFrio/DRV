"""Rolling-buffer smoother for the setpoint stream (locked default window 5).

Causal moving average over the last ``window`` samples: white jitter variance
drops by the window factor (std x 1/sqrt(5) ~= 0.45), and the group delay is
(window - 1) / 2 = 2 frames — inside the locked budget (jitter halved, lag
<= 2 frames). Cold starts average only the samples seen so far, so the first
setpoint passes through unchanged: no startup droop on engage.
"""

from collections import deque


class RollingSmoother:
    """Causal rolling-mean over a fixed-size sample window."""

    def __init__(self, window: int = 5) -> None:
        if window < 1:
            raise ValueError(f"window must be >= 1, got {window}")
        self._buf: deque[float] = deque(maxlen=window)

    def update(self, value: float) -> float:
        """Push one sample; return the mean of the current window."""
        self._buf.append(float(value))
        return sum(self._buf) / len(self._buf)

    def reset(self) -> None:
        self._buf.clear()

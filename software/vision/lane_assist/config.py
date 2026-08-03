"""YAML configuration for the lane_assist pipeline — the trust boundary.

Untrusted YAML is parsed exactly once, here, into the frozen ``VisionConfig``
value object; the rest of the package only ever sees validated values.
Locked defaults (plan .omo/plans/2026-08-03-lane-assist.md): gain 15
decideg/px, clamp ±12000 decideg (= PROTOCOL.md max), smoothing window 5.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml
from software.protocol.lap_proto import MAX_SETPOINT_DECIDEG

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "configs" / "default.yaml"

Point = tuple[float, float]
Roi = tuple[tuple[int, int], ...]


class ConfigError(ValueError):
    """Raised when a vision config is unreadable or violates the schema."""


@dataclass(frozen=True, slots=True)
class HoughConfig:
    """cv2.HoughLinesP parameters (theta stored in degrees, converted on use)."""

    rho: float
    theta_deg: float
    threshold: int
    min_line_length: int
    max_line_gap: int

    @property
    def theta_rad(self) -> float:
        return math.radians(self.theta_deg)


@dataclass(frozen=True, slots=True)
class HomographyConfig:
    """Optional bird's-eye IPM: 4 src points in the camera frame, 4 dst points."""

    enabled: bool
    src: tuple[Point, ...]
    dst: tuple[Point, ...]


@dataclass(frozen=True, slots=True)
class SerialConfig:
    port: str
    baud: int


@dataclass(frozen=True, slots=True)
class VisionConfig:
    """Validated, immutable pipeline configuration."""

    width: int
    height: int
    roi: Roi
    blur_ksize: int
    canny_low: int
    canny_high: int
    hough: HoughConfig
    slope_min: float
    lookahead: float
    gain_px: float
    clamp_decideg: int
    smoothing_window: int
    max_hold_frames: int
    serial: SerialConfig
    homography: HomographyConfig

    @property
    def lookahead_row(self) -> int:
        """Image row where the lane-center error is measured."""
        return int(self.lookahead * self.height)

    @classmethod
    def from_mapping(cls, mapping: Any) -> VisionConfig:
        """Parse an untrusted mapping (e.g. safe_load output) into VisionConfig."""
        if not isinstance(mapping, dict):
            raise _err("<root>", f"expected a mapping, got {type(mapping).__name__}")
        merged = _merge(_DEFAULTS, mapping)
        image = merged["image"]
        width = _num(image["width"], "image.width", lo=1, integer=True)
        height = _num(image["height"], "image.height", lo=1, integer=True)
        roi = _parse_roi(merged["roi"], width, height)
        pre = merged["preprocess"]
        blur = _num(pre["blur_ksize"], "preprocess.blur_ksize", lo=1, integer=True)
        if blur % 2 == 0:
            raise _err("preprocess.blur_ksize", f"blur kernel must be odd, got {blur}")
        canny_low = _num(pre["canny_low"], "preprocess.canny_low", lo=0, hi=255, integer=True)
        canny_high = _num(pre["canny_high"], "preprocess.canny_high", lo=0, hi=255, integer=True)
        if canny_low >= canny_high:
            raise _err(
                "preprocess.canny_low", f"must be < canny_high ({canny_low} >= {canny_high})"
            )
        hough = _parse_hough(merged["hough"])
        slope_min = _num(merged["slope_min"], "slope_min", lo=0.0)
        if slope_min <= 0:
            raise _err("slope_min", f"must be > 0, got {slope_min}")
        lookahead = _num(merged["lookahead"], "lookahead", lo=0.0, hi=1.0)
        if not 0.0 < lookahead < 1.0:
            raise _err("lookahead", f"must be strictly inside (0, 1), got {lookahead}")
        gain = _num(merged["gain_px"], "gain_px", lo=0.0)
        if gain <= 0:
            raise _err("gain_px", f"must be > 0, got {gain}")
        clamp = _num(
            merged["clamp_decideg"],
            "clamp_decideg",
            lo=1,
            hi=MAX_SETPOINT_DECIDEG,
            integer=True,
        )
        window = _num(merged["smoothing_window"], "smoothing_window", lo=1, integer=True)
        max_hold = _num(merged["max_hold_frames"], "max_hold_frames", lo=0, integer=True)
        serial = _parse_serial(merged["serial"])
        homography = _parse_homography(merged["homography"])
        return cls(
            width=int(width),
            height=int(height),
            roi=roi,
            blur_ksize=int(blur),
            canny_low=int(canny_low),
            canny_high=int(canny_high),
            hough=hough,
            slope_min=float(slope_min),
            lookahead=float(lookahead),
            gain_px=float(gain),
            clamp_decideg=int(clamp),
            smoothing_window=int(window),
            max_hold_frames=int(max_hold),
            serial=serial,
            homography=homography,
        )


def load_config(path: str | Path) -> VisionConfig:
    """Load and validate a YAML config file."""
    p = Path(path)
    try:
        text = p.read_text(encoding="utf-8")
    except OSError as exc:
        raise ConfigError(f"cannot read config file {p}: {exc}") from exc
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise ConfigError(f"cannot parse YAML in {p}: {exc}") from exc
    return VisionConfig.from_mapping(data)


_DEFAULTS: dict[str, Any] = {
    "image": {"width": 640, "height": 480},
    "roi": [[4, 264], [635, 264], [635, 479], [4, 479]],
    "preprocess": {"blur_ksize": 5, "canny_low": 50, "canny_high": 150},
    "hough": {
        "rho": 1,
        "theta_deg": 1,
        "threshold": 40,
        "min_line_length": 40,
        "max_line_gap": 25,
    },
    "slope_min": 0.5,
    "lookahead": 0.6,
    "gain_px": 15,
    "clamp_decideg": MAX_SETPOINT_DECIDEG,
    "smoothing_window": 5,
    "max_hold_frames": 3,
    "serial": {"port": "/dev/ttyACM0", "baud": 115200},
    "homography": {"enabled": False, "src": [], "dst": []},
}


def _err(key: str, reason: str) -> ConfigError:
    return ConfigError(f"config key '{key}': {reason}")


def _merge(base: dict[str, Any], override: dict[str, Any], path: str = "") -> dict[str, Any]:
    """Deep-merge override onto base; any key absent from base is rejected."""
    merged = dict(base)
    for key, value in override.items():
        dotted = f"{path}{key}"
        if key not in base:
            raise _err(dotted, f"unknown key (no such setting), got {value!r}")
        if isinstance(value, dict) and isinstance(base[key], dict):
            merged[key] = _merge(base[key], value, f"{dotted}.")
        else:
            merged[key] = value
    return merged


def _num(
    value: Any, key: str, *, lo: float | None = None, hi: float | None = None, integer: bool = False
) -> float:
    numeric = isinstance(value, (int, float)) and not isinstance(value, bool)
    if integer and not (numeric and float(value).is_integer()):
        raise _err(key, f"expected an integer, got {value!r}")
    if not numeric:
        raise _err(key, f"expected a number, got {value!r}")
    result = float(value)
    if lo is not None and result < lo:
        raise _err(key, f"must be >= {lo}, got {result}")
    if hi is not None and result > hi:
        raise _err(key, f"must be <= {hi}, got {result}")
    return result


def _points(value: Any, key: str) -> tuple[Point, ...]:
    if not isinstance(value, list):
        raise _err(key, f"expected a list of [x, y] points, got {value!r}")
    points = []
    for raw in value:
        valid = (
            isinstance(raw, list)
            and len(raw) == 2
            and all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in raw)
        )
        if not valid:
            raise _err(key, f"point {raw!r} is not a numeric [x, y] pair")
        points.append((float(raw[0]), float(raw[1])))
    return tuple(points)


def _parse_roi(value: Any, width: float, height: float) -> Roi:
    points = _points(value, "roi")
    if len(points) < 3:
        raise _err("roi", f"need at least 3 vertices, got {len(points)}")
    roi = tuple((int(x), int(y)) for x, y in points)
    for x, y in roi:
        if not (0 <= x <= width and 0 <= y <= height):
            raise _err("roi", f"vertex ({x}, {y}) outside {int(width)}x{int(height)} image")
    return roi


def _parse_hough(value: Any) -> HoughConfig:
    if not isinstance(value, dict):
        raise _err("hough", f"expected a mapping, got {value!r}")
    return HoughConfig(
        rho=_num(value["rho"], "hough.rho", lo=0.1),
        theta_deg=_num(value["theta_deg"], "hough.theta_deg", lo=0.01),
        threshold=int(_num(value["threshold"], "hough.threshold", lo=1, integer=True)),
        min_line_length=int(
            _num(value["min_line_length"], "hough.min_line_length", lo=1, integer=True)
        ),
        max_line_gap=int(_num(value["max_line_gap"], "hough.max_line_gap", lo=0, integer=True)),
    )


def _parse_serial(value: Any) -> SerialConfig:
    if not isinstance(value, dict):
        raise _err("serial", f"expected a mapping, got {value!r}")
    port = value["port"]
    if not isinstance(port, str) or not port:
        raise _err("serial.port", f"expected a non-empty device path, got {port!r}")
    baud = _num(value["baud"], "serial.baud", lo=1, integer=True)
    return SerialConfig(port=port, baud=int(baud))


def _parse_homography(value: Any) -> HomographyConfig:
    if not isinstance(value, dict):
        raise _err("homography", f"expected a mapping, got {value!r}")
    enabled = value["enabled"]
    if not isinstance(enabled, bool):
        raise _err("homography.enabled", f"expected true/false, got {enabled!r}")
    src = _points(value["src"], "homography.src")
    dst = _points(value["dst"], "homography.dst")
    if enabled and (len(src) != 4 or len(dst) != 4):
        raise _err(
            "homography",
            f"enabled requires exactly 4 src and 4 dst points, got {len(src)}/{len(dst)}",
        )
    return HomographyConfig(enabled=enabled, src=src, dst=dst)

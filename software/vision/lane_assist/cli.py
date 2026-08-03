"""lane_assist CLI: calibrate | run | replay.

PI DEPLOYMENT NOTE: ``calibrate`` needs a GUI OpenCV build. This dev/CI box
ships opencv-python-headless (GUI calls raise cv2.error, handled cleanly); on
the Pi 5 swap to opencv-python — see software/vision/requirements.txt — for
the interactive tuning windows. All GUI calls live only inside the calibrate
code path, so importing this module on a headless box is always safe.

``replay --synthetic`` reuses the test-suite's synthetic frame generator
(tests/synth.py, loaded by path) so the replayed geometry is exactly the
geometry the pipeline is tested against.
"""

from __future__ import annotations

import argparse
import importlib.util
import itertools
import math
import sys
import time
from collections.abc import Callable, Iterator
from dataclasses import replace
from pathlib import Path
from types import ModuleType

import cv2
import numpy as np
import serial
from lane_assist.config import DEFAULT_CONFIG_PATH, VisionConfig, load_config
from lane_assist.detect import detect_edges
from lane_assist.pipeline import LanePipeline
from lane_assist.serial_link import SerialLink, pyserial_factory
from software.protocol import lap_proto

EMIT_PERIOD_S = 0.1  # locked 10 Hz setpoint cadence


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="lane_assist",
        description="DRV lane-assist vision node (classical OpenCV -> LAP serial).",
    )
    parser.add_argument("--config", default=str(DEFAULT_CONFIG_PATH), help="YAML config path")
    sub = parser.add_subparsers(dest="command", required=True)

    calibrate = sub.add_parser("calibrate", help="interactive ROI/Canny tuning (GUI)")
    calibrate.add_argument("--camera", type=int, default=0)
    calibrate.add_argument("--synthetic", action="store_true", help="tune on synthetic frames")

    run = sub.add_parser("run", help="camera -> pipeline -> serial setpoints")
    run.add_argument("--camera", type=int, default=0)
    run.add_argument("--port", default=None, help="override serial port from config")

    replay = sub.add_parser("replay", help="video file or synthetic frames -> LAP frames")
    source = replay.add_mutually_exclusive_group(required=True)
    source.add_argument("--video", default=None, help="video file path")
    source.add_argument("--synthetic", action="store_true", help="generate frames in-process")
    replay.add_argument("--frames", type=int, default=100, help="max frames to emit")
    replay.add_argument("--port", default=None, help="write to serial instead of stdout")
    return parser


def main(
    argv: list[str] | None = None,
    *,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    write: Callable[[bytes], None] | None = None,
) -> int:
    args = build_parser().parse_args(argv)
    sink = write if write is not None else _stdout_sink
    match args.command:
        case "calibrate":
            return _cmd_calibrate(args)
        case "run":
            return _cmd_run(args, clock=clock, sleep=sleep)
        case "replay":
            return _cmd_replay(args, clock=clock, sleep=sleep, write=sink)
        case _ as unreachable:
            raise AssertionError(f"unhandled command {unreachable!r}")


def _stdout_sink(data: bytes) -> None:
    sys.stdout.buffer.write(data)
    sys.stdout.buffer.flush()


def _load_synth() -> ModuleType:
    path = Path(__file__).resolve().parent.parent / "tests" / "synth.py"
    spec = importlib.util.spec_from_file_location("lane_assist_synth", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load synthetic generator at {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _synthetic_frames() -> Iterator[np.ndarray]:
    synth = _load_synth()
    i = 0
    while True:
        yield synth.lane_frame(offset_px=40.0 * math.sin(2.0 * math.pi * i / 50.0))
        i += 1


def _camera_frames(index: int) -> Iterator[np.ndarray]:
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise RuntimeError(f"cannot open camera {index}")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                return
            yield frame
    finally:
        cap.release()


def _video_frames(path: str) -> Iterator[np.ndarray]:
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        raise RuntimeError(f"cannot open video file {path}")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                return
            yield frame
    finally:
        cap.release()


def _emit_loop(
    frames: Iterator[np.ndarray],
    pipeline: LanePipeline,
    write: Callable[[bytes], None],
    clock: Callable[[], float],
    sleep: Callable[[float], None],
    max_frames: int,
) -> tuple[int, float]:
    """Process frames and emit <S,...>/<PING> on a paced 10 Hz schedule."""
    start = clock()
    sent = 0
    for frame in itertools.islice(frames, max_frames):
        result = pipeline.process(frame)
        payload = (
            lap_proto.encode_setpoint(result.decideg)
            if result is not None
            else lap_proto.encode_ping()
        )
        write(payload)
        sent += 1
        delay = start + sent * EMIT_PERIOD_S - clock()
        if delay > 0:
            sleep(delay)
    return sent, clock() - start


def _cmd_replay(
    args: argparse.Namespace,
    *,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
    write: Callable[[bytes], None],
) -> int:
    cfg = load_config(args.config)
    pipeline = LanePipeline(cfg)
    frames = _synthetic_frames() if args.synthetic else _video_frames(args.video)
    sink: Callable[[bytes], None] = write
    close: Callable[[], None] | None = None
    if args.port:
        try:
            transport = pyserial_factory(args.port, cfg.serial.baud)()
        except (serial.SerialException, OSError) as exc:
            print(f"replay: cannot open {args.port}: {exc}", file=sys.stderr)
            return 2
        sink = transport.write
        close = transport.close
    try:
        sent, elapsed = _emit_loop(frames, pipeline, sink, clock, sleep, args.frames)
    except RuntimeError as exc:
        print(f"replay: {exc}", file=sys.stderr)
        return 2
    finally:
        if close is not None:
            close()
    rate = sent / elapsed if elapsed > 0 else 0.0
    print(f"replay: emitted {sent} frames in {elapsed:.2f}s ({rate:.1f} Hz)", file=sys.stderr)
    return 0


def _cmd_run(
    args: argparse.Namespace,
    *,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
) -> int:
    cfg = load_config(args.config)
    pipeline = LanePipeline(cfg)
    port = args.port or cfg.serial.port
    link = SerialLink(pyserial_factory(port, cfg.serial.baud), clock=clock)
    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        print(f"run: cannot open camera {args.camera}", file=sys.stderr)
        return 2
    print(f"run: camera {args.camera} -> {port} @ {cfg.serial.baud} (Ctrl-C to stop)", file=sys.stderr)
    try:
        while True:
            ok, frame = cap.read()
            if ok:
                result = pipeline.process(frame)
                if result is not None:
                    link.update_setpoint(result.decideg)
            link.maintain()
            for inbound in link.poll():
                print(f"run: rx {inbound}", file=sys.stderr)
            sleep(0.05)  # 20 Hz service loop; SerialLink gates emission to 10 Hz
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        link.close()
    return 0


def _cmd_calibrate(args: argparse.Namespace) -> int:
    cfg = load_config(args.config)
    window = "lane_assist calibrate"
    try:
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        cv2.createTrackbar("canny_low", window, cfg.canny_low, 255, lambda _v: None)
        cv2.createTrackbar("canny_high", window, cfg.canny_high, 255, lambda _v: None)
        cv2.createTrackbar("roi_top_pct", window, 55, 95, lambda _v: None)
        frames = _synthetic_frames() if args.synthetic else _camera_frames(args.camera)
        for frame in frames:
            tuned = _tuned_config(cfg, window)
            cv2.imshow(window, detect_edges(frame, tuned))
            if cv2.waitKey(30) & 0xFF in (ord("q"), 27):
                break
        cv2.destroyAllWindows()
    except cv2.error:
        print(
            "calibrate requires a GUI OpenCV build. This box ships "
            "opencv-python-headless; on the Pi 5 swap to opencv-python "
            "(see software/vision/requirements.txt).",
            file=sys.stderr,
        )
        return 2
    except RuntimeError as exc:
        print(f"calibrate: {exc}", file=sys.stderr)
        return 2
    return 0


def _tuned_config(cfg: VisionConfig, window: str) -> VisionConfig:
    low = cv2.getTrackbarPos("canny_low", window)
    high = cv2.getTrackbarPos("canny_high", window)
    top_pct = max(cv2.getTrackbarPos("roi_top_pct", window), 5)
    y_top = int(cfg.height * top_pct / 100)
    return replace(
        cfg,
        canny_low=low,
        canny_high=max(high, low + 1),
        roi=(
            (4, y_top),
            (cfg.width - 5, y_top),
            (cfg.width - 5, cfg.height - 1),
            (4, cfg.height - 1),
        ),
    )


if __name__ == "__main__":
    raise SystemExit(main())

# DRV — DIY Low-Speed Lane Assist (steering-only, bench + closed lot)

Pi 5 (OpenCV lane detection) → 115200 UART framed protocol → Arduino Mega safety supervisor
(AccelStepper + A4988 + NEMA17) → 6:1 pinion/ring gear clamped to a hydraulic-assist steering
wheel. mmWave radar (Acconeer XM125; HC-SR04 in sim) is a proximity auto-disengage watchdog only.
**No throttle, no brake, no CAN bus.** Bench + closed-lot use, <10 mph, engine running (hydraulic
assist active), driver hands on wheel — the driver always overpowers the motor.

## Layout
- `hardware/` — build123d parametric CAD (ring gear, pinion, motor mount, enclosure) + STEP/STL/DXF
- `software/protocol/` — PROTOCOL.md contract + `lap_proto.py` framer/parser + tests
- `software/vision/` — `lane_assist` package (classical CV), configs, synthetic-image pytest
- `software/firmware/lap_firmware/` — canonical Arduino sketch (safety state machine)
- `circuitry/wokwi/` — Wokwi simulation (diagram.json, synced sketch, TESTLOG.md transcripts)

## Locked constants
See `.omo/plans/2026-08-03-lane-assist.md` — protocol grammar, gearing math (m=2.5, z=156/26,
6:1, center 227.5 mm), pin map, motion limits (±12000 decideg, 300 ddg/s), proximity hysteresis
(1500/1700 mm). Do not re-derive; change only via plan amendment.

## Rules for agents
- Failsafes live in FIRMWARE, never in the Pi: 250 ms serial watchdog, e-stop → driver ENABLE cut,
  hard angle/rate limits, proximity auto-disengage, fault latch-out (cleared only by `<RST>` with
  engage OFF, or power cycle).
- TDD: failing test (RED) before production code (GREEN); capture both.
- Delegated agents never `git commit` — the orchestrator commits at wave gates.
- Dev box uses `opencv-python-headless`; swap to `opencv-python` on the Pi for GUI calibration.
- Tooling: `uv`, `arduino-cli`, `wokwi-cli` live in `~/.local/bin` (NOT on PATH) — use explicit paths.
  Python work always uses the project venv: `/home/aj/Desktop/DRV/.venv/bin/python`.

# DRV — DIY Low-Speed Lane Assist

Steering-only lane-assist prototype for bench and closed-lot testing.

Architecture:
- Raspberry Pi 5 runs classical OpenCV lane detection
- Arduino Mega 2560 runs the safety supervisor firmware
- A4988 + NEMA17 drive a 6:1 pinion/ring steering-wheel gear
- Proximity sensing is a watchdog only, not a navigation input

**Safety scope:** no throttle, no brake, no CAN bus. The driver must always be able to overpower the motor.

## Current repo status

Included:
- protocol contract + Python parser/framer
- vision pipeline with synthetic tests
- Arduino Mega firmware
- Wokwi simulation scenarios and transcripts
- parametric CAD for ring gear, pinion, motor mount, and enclosure

## Docs

- BOM: `docs/BOM.md`
- Build guide: `docs/BUILD.md`
- Protocol: `software/protocol/PROTOCOL.md`
- Firmware notes: `software/firmware/lap_firmware/`
- Wokwi evidence: `circuitry/wokwi/TESTLOG.md`

## Quick checks

```bash
.venv/bin/python -m pytest software/protocol software/vision -q
```

```bash
WOKWI_CLI_TOKEN=... circuitry/wokwi/run_scenarios.sh
```

## Safety reminder

Bench and closed-lot use only. Engine running for hydraulic assist, hands on wheel, and no operation that obstructs the airbag or normal driver control.

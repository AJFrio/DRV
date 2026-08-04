# Wokwi Scenario Test Log
Started: 2026-08-03T17:00:09-06:00

## 2026-08-03 Full Scenario Suite

Command:

```sh
WOKWI_CLI_TOKEN=... circuitry/wokwi/run_scenarios.sh
```

Result:

```text
s1_happy PASS
s2_watchdog PASS
s3_estop PASS
s4_proximity PASS
```

Evidence artifacts:

- `artifacts/s1_happy-stdout.log` / `screenshots/s1_happy.png`
  - DISENGAGED boot status observed: `<A,0,0,0*5D>`
  - ENGAGED status observed: `<A,1,0,0*5C>`
  - Repeated `<S,+00300*67>` setpoints converged to `<A,1,297,0*50>`.
- `artifacts/s2_watchdog-stdout.log` / `screenshots/s2_watchdog.png`
  - Watchdog fault event observed: `<EVT,1*5A>`
  - Latched FAULT status observed: `<A,2,0,1*5E>`
  - Engage released + `<RST*55>` cleared to `<A,0,0,0*5D>`.
- `artifacts/s3_estop-stdout.log` / `screenshots/s3_estop.png`
  - E-stop event observed: `<EVT,2*59>`
  - ESTOP latch status observed: `<A,3,0,2*5C>`.
- `artifacts/s4_proximity-stdout.log` / `screenshots/s4_proximity.png`
  - Proximity event prefix observed: `<EVT,3,` with measured sim distance `398` mm.
  - Auto-disengaged to `<A,0,0,0*5D>`.
  - Re-armed after clear-distance hold and re-engaged to `<A,1,0,0*5C>`.

Notes:

- S2 exposed a reset-probe ordering bug: firmware disabled `EN_OUT` before sampling `EN_SENSE`, so the reset probe could not observe the released-low condition. Fixed by sampling `EN_SENSE` first, then disabling `EN_OUT`.
- `run_scenarios.sh` captures screenshots at 500 ms so fast scenarios still produce screenshot artifacts before completion.

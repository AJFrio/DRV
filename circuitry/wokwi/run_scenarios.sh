#!/bin/sh
set -eu
: "${WOKWI_CLI_TOKEN:?set WOKWI_CLI_TOKEN to run Wokwi CI scenarios}"
ROOT=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
PROJECT="$ROOT/circuitry/wokwi"
mkdir -p "$PROJECT/artifacts" "$PROJECT/screenshots"
for scenario in s1_happy s2_watchdog s3_estop s4_proximity; do
  out="$PROJECT/artifacts/${scenario}-stdout.log"
  serial="$PROJECT/artifacts/${scenario}-serial.log"
  shot="$PROJECT/screenshots/${scenario}.png"
  rm -f "$out" "$serial" "$shot"
  # wokwi-cli currently keeps the process alive after scenario completion when a
  # screenshot is requested; the wrapper treats the scenario-completed marker as
  # success and still captures the serial log + screenshot.
  timeout 15s /home/aj/.local/bin/wokwi-cli "$PROJECT" \
    --timeout 8000 \
    --scenario "scenarios/${scenario}.yaml" \
    --serial-log-file "$serial" \
    --screenshot-part mega \
    --screenshot-time 500 \
    --screenshot-file "$shot" >"$out" 2>&1 || true
  grep -q "Scenario completed successfully" "$out"
  test -s "$serial"
  test -s "$shot"
  printf '%s PASS\n' "$scenario"
done

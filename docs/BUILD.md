# DRV Build Guide

This guide builds the project in the safest order:

1. software checks
2. bench electronics
3. bench actuator
4. mechanical fit checks
5. closed-lot install planning

Do **not** start with the car. Prove the chain on the bench first.

---

## 0. Read the safety scope first

This project is steering-only assist for bench and closed-lot use at very low speed.

Non-negotiables:
- No throttle control
- No brake control
- No CAN bus control
- Driver hands on wheel
- Engine running for hydraulic assist
- Driver must always be able to overpower the motor
- Never obstruct the airbag or required vehicle controls

If any of those are not true for your setup, stop.

---

## 1. Clone and set up the repo

```bash
git clone https://github.com/AJFrio/DRV.git
cd DRV
```

Recommended tools on the dev box:
- `uv`
- `arduino-cli`
- `wokwi-cli` (optional but useful for sim validation)

This repo currently uses:
- Python for protocol + vision
- Arduino firmware for the safety supervisor
- build123d for CAD
- Wokwi for simulation evidence

---

## 2. Run the software test suite

Create/use the project venv and run the protocol + vision tests.

```bash
uv venv .venv
uv pip install -r software/vision/requirements.txt
.venv/bin/python -m pytest software/protocol software/vision -q
```

Expected result: tests pass.

---

## 3. Review the locked protocol and firmware constants

Read these before wiring anything:

- `software/protocol/PROTOCOL.md`
- `software/firmware/lap_firmware/pins.h`
- `software/firmware/lap_firmware/config.h`

Key facts:
- Serial: 115200 8N1
- Pi → Mega setpoint frame: `<S,±ddddd*HH>`
- Watchdog: 250 ms
- Hard limit: ±12000 decideg
- Rate limit: 300 decideg/s
- Mega pins:
  - D2 STEP
  - D3 DIR
  - D4 EN_OUT
  - D5 EN_SENSE
  - D6 TRIG
  - D7 ECHO
  - D8 ENGAGE_SW
  - D9 BUZZER
  - D10 green LED
  - D11 red LED
  - A0 sim distance pot
  - D20/D21 real-build XM125 I2C

---

## 4. Flash the Mega

Compile and upload the canonical firmware:

```bash
arduino-cli compile --fqbn arduino:avr:mega software/firmware/lap_firmware
arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:mega software/firmware/lap_firmware
```

Open a serial monitor at 115200 baud.

Expected boot telemetry:
- `<A,0,0,0*HH>` repeating at about 10 Hz

That means DISENGAGED, pos 0, fault 0.

---

## 5. Build the bench electronics first

Wire the minimum bench set:

### A4988 / Mega
- Mega D2 → A4988 STEP
- Mega D3 → A4988 DIR
- Mega D4 → A4988 ENABLE node
- Mega D5 → same ENABLE node for cross-check
- Mega GND → A4988 GND
- Mega 5V → A4988 VDD
- A4988 SLEEP ↔ RESET tied together
- A4988 MS1 = HIGH
- A4988 MS2 = HIGH
- A4988 MS3 = LOW
- A4988 VMOT → fused 12 V
- A4988 GND → 12 V ground

### Required fail-safe pieces
- 10 kΩ pull-up on the ENABLE node
- E-stop path in series with the ENABLE logic
- Green LED + 220 Ω resistor on D10
- Red LED + 220 Ω resistor on D11
- Buzzer on D9
- Engage switch to GND on D8

### Proximity
For bench bring-up, either:
- use HC-SR04 on D6/D7, or
- use the sim pot path on A0 if you are matching the Wokwi setup

---

## 6. Set the A4988 current limit before connecting the motor to a mechanism

Do this on the bench supply first.

Target from the plan:
- VREF ≈ 0.65 V for about 1.2 A with Rs = 0.068 Ω
- Verify the actual sense-resistor value on your A4988 carrier before relying on that number

Procedure:
1. Disconnect the stepper motor.
2. Power logic and VMOT.
3. Measure VREF on the driver pot wiper.
4. Adjust slowly to the target.
5. Power down before reconnecting anything.

---

## 7. Run the Wokwi simulation suite

If you want to reproduce the repo’s simulation evidence:

```bash
WOKWI_CLI_TOKEN=... circuitry/wokwi/run_scenarios.sh
```

Expected result:
- `s1_happy PASS`
- `s2_watchdog PASS`
- `s3_estop PASS`
- `s4_proximity PASS`

Artifacts:
- `circuitry/wokwi/artifacts/`
- `circuitry/wokwi/screenshots/`
- `circuitry/wokwi/TESTLOG.md`

---

## 8. Print or fabricate the mechanical parts

Start with bench fit-check prints, not final car parts.

### Ring gear
Use:
- `hardware/ring_gear/ring_gear_seg.stl` for a printed segment
- `hardware/ring_gear/ring_gear.dxf` for the metal laser-cut route

Default split is 4 segments.

### Pinion
Use:
- `hardware/pinion/pinion.stl`

### Motor mount
Use:
- `hardware/motor_mount/motor_mount.stl`

### Enclosure
Use:
- `hardware/enclosure/enclosure.stl`

---

## 9. Measure the vehicle before final fabrication

The repo contains real geometry, but the car still decides the final fit.

Measure and record:
1. Steering wheel rim OD
2. Rim cross-section diameter
3. Spoke clearance
4. Steering-column shroud OD
5. Plate-to-shroud standoff
6. Airbag and trim clearance

If needed, regenerate CAD with your measured values before final cutting/printing.

---

## 10. Assembly renderings

These renders come straight from the repo CAD sources and show how the printed/cut parts come together.

### 10.1 Ring-gear assembly on the wheel

Isometric view of the full split ring-gear assembly: four arc segments joined into one ring, external spur teeth, and four bolted clamp lugs (red) spaced 90° apart. The open center drops over the steering-wheel rim.

![Ring gear assembly, isometric](../hardware/ring_gear/snapshot_asm_iso_20260803T213119Z.png)

Top view of the same assembly: continuous tooth ring, segment joints, and the four clamp lugs at 12/3/6/9 o'clock with their 8-hole fishplate patterns.

![Ring gear assembly, top](../hardware/ring_gear/snapshot_asm_top_20260803T213119Z.png)

Assembly notes:
- Close each joint with two fishplate straps (top/bottom), 8×M5 bolts + washers + nuts.
- Shim the 1.5 mm joint gaps to set rim-pad clamp preload, then torque evenly across joints.
- Mount the pinion at a segment center (45° from every joint) so split joints never carry the mesh under load.

### 10.2 Pinion and hub on the NEMA17 shaft

Close-up of the printed pinion: spur teeth, solid web, central hub boss, D-bore matching the NEMA17 shaft flat, and the radial grub-screw pocket in the hub wall.

![Pinion with hub](../hardware/pinion/pinion_hub_20260803T212603Z.png)

Assembly notes:
- Slide the hub onto the Ø5 mm shaft with the D-bore flat registered to the shaft flat.
- Install both M4 grub screws (90° apart): one lands on the flat, the other at 90°.
- Pinion teeth must stay within z ±6 mm of the ring mid-plane or they strike the joint straps.

### 10.3 Motor mount and reaction arm

Isometric of the two-part mount: the blue motor plate carries the NEMA17 (4×M3 pattern, pilot recess) on a gusseted pedestal; the long gray reaction arm reaches back to a semicircular saddle that nests on the steering-column shroud, with slots for stainless band clamps.

![Motor mount assembly](../hardware/motor_mount/snapshot_mount_20260803T212559Z.png)

Fit-check view with the NEMA17 envelope (orange) seated on the plate, showing the motor-to-mount relationship and the reaction-arm reach.

![Motor mount fit-check with motor envelope](../hardware/motor_mount/snapshot_fitcheck_20260803T212556Z.png)

Assembly notes:
- Bolt the plate to the reaction arm through the slotted M5 holes; slots give 227.5 ± 3 mm mesh adjustment.
- Clamp the saddle to the column shroud with band clamps through the wing slots.
- `SHROUD_DIA` and `STANDOFF` are MEASURE-ME — verify on the car before final parts.

### 10.4 Controls enclosure

Isometric of the controls enclosure with lid: e-stop hole (Ø22), slide-switch cutout, 2× LED holes, buzzer hole with sound-port ring, and four M3 lid-screw bosses.

![Controls enclosure](../hardware/enclosure/enclosure_20260803T215346Z.png)

Assembly notes:
- Panel-mount the e-stop, engage switch, LEDs, and buzzer in the lid cutouts.
- Close with 4×M3 screws into the corner bosses.

---

## 11. Assemble the bench actuator

1. Mount the NEMA17 to the motor plate with 4×M3 screws.
2. Fit the pinion to the motor shaft.
3. Install the two M4 grub screws at 90°.
4. Assemble the ring gear around the wheel or bench fixture.
5. Close each joint with fishplate straps, M5 hardware, washers, and shims.
6. Attach the reaction arm to the mount.
7. Set mesh center distance to 227.5 mm nominal using the slotted adjustment.

Check by hand:
- no binding
- no obvious backlash jump
- no strap interference with the pinion
- wheel can still be overpowered manually

---

## 12. Bench bring-up sequence

Use this order every time:

1. Mega only, no motor power
2. Confirm boot status `<A,0,0,0*HH>`
3. Add engage switch and confirm state transitions
4. Add e-stop path and confirm ESTOP latch behavior
5. Add proximity input and confirm auto-disengage
6. Add A4988 logic power only
7. Add VMOT with motor disconnected from mechanism
8. Confirm STEP/DIR motion on the bare motor
9. Couple to the bench steering fixture
10. Only then consider vehicle installation

---

## 13. Pi vision bring-up

On the Pi 5:

1. Install the camera.
2. Set up the Python environment.
3. Swap OpenCV package if GUI calibration is needed (`opencv-python` instead of headless).
4. Run replay first:

```bash
PYTHONPATH=software/vision:. .venv/bin/python -m lane_assist.cli replay --synthetic --frames 5
```

Expected:
- valid LAP frames at 10 Hz

Then connect the Mega and move to live serial only after replay works.

---

## 14. Real-build radar swap

The real proximity sensor is the Acconeer XM125, not the bench pot.

Required before use:
1. Flash XM125 with `i2c_distance_detector`
2. Add a 3.3 V ↔ 5 V level shifter on D20/D21
3. Replace the distance driver internals behind `distance.h` without changing the firmware interface

Do not connect XM125 directly to 5 V logic.

---

## 15. First closed-lot checklist

Before any vehicle motion:

- Engine running, hydraulic assist active
- Driver seated, hands on wheel
- E-stop reachable
- Enable LED state understood
- Fault LED state understood
- Proximity sensor mounted and aimed
- Ring gear clamped firmly
- Motor mount reaction path secure
- Airbag and trim clear
- Vehicle in closed lot, <10 mph plan only

Abort if:
- mesh feels rough by hand
- wheel cannot be overpowered easily
- telemetry does not stream
- any latch/reset behavior is inconsistent

---

## 16. Useful repo references

- BOM: `docs/BOM.md`
- Protocol: `software/protocol/PROTOCOL.md`
- Firmware: `software/firmware/lap_firmware/`
- Wokwi sim: `circuitry/wokwi/`
- CAD sources: `hardware/`
- Locked plan: `.omo/plans/2026-08-03-lane-assist.md`

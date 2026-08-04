# DRV Bill of Materials (BOM)

This BOM covers the current steering-only, low-speed lane-assist prototype.

Scope:
- Bench/simulation electronics
- Bench actuator test
- Real closed-lot hardware build

Safety scope remains unchanged: **no throttle, no brake, no CAN bus**. The driver must always be able to overpower the motor.

---

## 1. Core compute and control

| Qty | Item | Notes |
|---:|---|---|
| 1 | Raspberry Pi 5 | Vision node; runs `software/vision/` |
| 1 | Pi 5-compatible camera | 640x480@30 target; used by `lane_assist` |
| 1 | Arduino Mega 2560 | Safety supervisor firmware (`software/firmware/lap_firmware/`) |
| 1 | USB cable for Pi ↔ Mega | Serial link, 115200 baud |
| 1 | Pi 5 power supply | Sized for Pi 5 + camera |
| 1 | microSD card / OS media for Pi | 32 GB+ recommended |

## 2. Motor and driver

| Qty | Item | Notes |
|---:|---|---|
| 1 | NEMA17 stepper motor, Ø5 mm shaft | Reference model: `hardware/reference/nema17.step` |
| 1 | A4988 stepper driver carrier | Firmware assumes STEP/DIR/ENABLE control |
| 1 | Heatsink for A4988 | Recommended |
| 1 | 12 V supply for VMOT | Must be fused and switched safely |
| 1 | Buck converter 12 V → 5 V | For logic if not using a separate 5 V source |
| 1 | Electrolytic capacitor for VMOT rail | Typically 100 µF+ near driver |
| 1 | 10 kΩ resistor | ENABLE pull-up (mandatory fail-safe) |
| 2 | 220 Ω resistors | Green/red LED current limiting |

## 3. Operator controls and indicators

| Qty | Item | Notes |
|---:|---|---|
| 1 | E-stop switch / button, panel mount | Real build should use NC-series behavior |
| 1 | Engage switch | Momentary or toggle to GND on D8 |
| 1 | Active buzzer | D9 proximity alert |
| 1 | Green LED, 5 mm | D10 ENGAGED indicator |
| 1 | Red LED, 5 mm | D11 FAULT/ESTOP indicator |
| 1 | Controls enclosure | `hardware/enclosure/enclosure.step` / `.stl` |

## 4. Proximity sensing

### Bench / simulation path

| Qty | Item | Notes |
|---:|---|---|
| 1 | HC-SR04 ultrasonic sensor | Canonical non-sim path on D6/D7 |
| 1 | Potentiometer (sim only) | A0 distance override when `SIM_DISTANCE_POT=1` |

### Real-build path

| Qty | Item | Notes |
|---:|---|---|
| 1 | Acconeer XM125 radar module | Real proximity watchdog sensor |
| 1 | I2C level shifter, 3.3 V ↔ 5 V | Mandatory on D20/D21 |
| — | XM125 firmware flashing capability | Must flash `i2c_distance_detector` |

## 5. Mechanical / CAD-manufactured parts

| Qty | Item | Source |
|---:|---|---|
| 1 set | Split ring gear, 4 segments default | `hardware/ring_gear/ring_gear.step`, `ring_gear_seg.step/.stl`, `ring_gear.dxf` |
| 1 | Pinion gear + hub | `hardware/pinion/pinion.step/.stl` |
| 1 | Motor mount plate + reaction arm | `hardware/motor_mount/motor_mount.step/.stl` |
| 1 | Controls enclosure | `hardware/enclosure/enclosure.step/.stl` |

### Mechanical hardware and fasteners

| Qty | Item | Notes |
|---:|---|---|
| 32 | M5 bolts for ring-gear joints | 8 per joint × 4 joints; length per final strap stack |
| 32 | M5 washers | Ring-gear joints |
| 32 | M5 nuts | Ring-gear joints |
| 8 | Fishplate straps | 2 per joint; laser-cut from ring DXF sheet |
| 4 | M3 screws for NEMA17 mounting | Motor face pattern 4×M3 on 31 mm square |
| 4 | M5 bolts for motor plate to reaction arm | Through slotted adjustment pattern |
| 4 | M5 washers | Motor mount |
| 4 | M5 nuts | Motor mount |
| 2 | M4 grub screws | Pinion hub, 90° apart |
| 4 | M3 screws for enclosure lid | 4 lid bosses |
| 1 lot | Rubber/felt rim pads | Ring-gear clamp jaws |
| 1 lot | Joint shims | 1.5 mm joint-gap setup / clamp preload |
| 1 lot | Stainless band clamps or equivalent | Reaction-arm shroud clamp |
| 1 lot | Wire, crimps, heat shrink, strain relief | Panel wiring and motor wiring |
| 1 lot | Fuse holder + fuse | 12 V feed protection |

## 6. Bench-test consumables

| Qty | Item | Notes |
|---:|---|---|
| 1 | Multimeter | VREF setup, continuity, rail checks |
| 1 | Small screwdriver for A4988 VREF | Non-metallic preferred |
| 1 | Bench power supply | Safer first-power testing |
| 1 | Printed steering-wheel test fixture or donor wheel | Bench mesh validation |
| 1 | Calipers | MEASURE-ME checks: wheel OD, shroud OD, clearances |

---

## 7. Optional / recommended extras

| Qty | Item | Why |
|---:|---|---|
| 1 | 10 µF capacitor for Mega reset-disable note | Optional after setup to reduce USB auto-reset nuisance |
| 1 | Inline power switch for 12 V motor rail | Fast manual cutoff |
| 1 | Enclosure for Mega/A4988 electronics | Strain relief and debris protection |
| 1 | Cable sleeving / conduit | Vehicle installation cleanliness |
| 1 | Wokwi CLI access | Runs `circuitry/wokwi/run_scenarios.sh` |

---

## 8. Repo-sourced fabrication outputs

Use these files if you are printing/cutting the current design:

- Ring gear:
  - `hardware/ring_gear/ring_gear.step`
  - `hardware/ring_gear/ring_gear_seg.step`
  - `hardware/ring_gear/ring_gear_seg.stl`
  - `hardware/ring_gear/ring_gear.dxf`
- Pinion:
  - `hardware/pinion/pinion.step`
  - `hardware/pinion/pinion.stl`
- Motor mount:
  - `hardware/motor_mount/motor_mount.step`
  - `hardware/motor_mount/motor_mount.stl`
- Enclosure:
  - `hardware/enclosure/enclosure.step`
  - `hardware/enclosure/enclosure.stl`

---

## 9. MEASURE-ME items before buying or cutting final car parts

Confirm these on the actual vehicle before final fabrication:

1. Steering wheel rim OD (`wheel_od`, default 370 mm)
2. Rim cross-section diameter and pad clearance
3. Spoke clearance under ring lugs
4. Steering-column shroud OD (`SHROUD_DIA`, default 60 mm placeholder)
5. Plate-to-shroud standoff (`STANDOFF`, default 40 mm placeholder)
6. Airbag/trim clearance around the wheel and column

If any of these differ materially, regenerate the CAD before cutting metal or printing final car parts.

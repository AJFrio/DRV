# GEARING.md — locked gearing math + derived dimensions (T3 ring gear)

Single source of truth for the 6:1 pinion/ring steering-assist drive. Constants below are
**LOCKED** by `.omo/plans/2026-08-03-lane-assist.md` — do not re-derive; change only via plan
amendment. Other parts (pinion T4, motor mount T5) grep constants from this file.

## Locked constants

| Constant | Value | Notes |
|---|---|---|
| module `m` | 2.5 mm | |
| pressure angle `PA` | 20° | full-depth involute |
| `BAND_T` | 10 mm | gear band radial thickness above rim |
| face width | 12 mm | |
| backlash allowance | 0.15 mm | applied as tooth-thickness thinning on the ring |
| default `wheel_od` | 370 mm | **MEASURE-ME**: measure your steering wheel rim OD before printing |
| default ring | z=156, PCD 390, OD 395, root 383.75 | = wheel_od 370 + 2×10 band |
| default pinion | z=26, PCD 65, OD 70 | sibling task T4 |
| ratio | 6.0:1 | |
| center distance | 227.5 mm | |

## Parametric formulas (locked)

```
PCD_ring  = wheel_od + 2*BAND_T          # pitch circle, mm
z_ring    = round(PCD_ring / m)          # recompute PCD from integer z: PCD = m*z_ring
z_pinion  = round(z_ring / 6)            # keep ratio ≈ 6:1
center    = m*(z_ring + z_pinion)/2      # recompute from integers
```

## Derived dimensions — default build (wheel_od = 370)

| Symbol | Value | Formula |
|---|---|---|
| PCD_ring | 390.00 mm | 370 + 2×10 |
| z_ring | 156 | round(390/2.5) |
| tip (OD) | 395.00 mm | m(z+2) |
| root | 383.75 mm | m(z−2.5) |
| base circle | 366.481 mm | PCD·cos(20°) |
| circular pitch | 7.8540 mm | π·m |
| tooth thickness @ pitch | 3.7770 mm | π·m/2 − 0.15 backlash |
| space width @ pitch | 4.0770 mm | π·m/2 + 0.15 |
| z_pinion | 26 | round(156/6) |
| center distance | 227.50 mm | 2.5·(156+26)/2 |
| jaw bore Ø (JAW_R×2) | 371.6 mm | wheel_od + 2·(PAD_T − POCKET_DEPTH) = 370 + 2·(2.0−1.2) |
| ring tip-to-tip over lugs | Ø436.0 mm | lugs reach R_PCD+23 = 218 |

Flank is a **true involute** (point-sampled `Spline`, 12 stations/root→tip). Root circle
(191.875) > base circle (183.241), so the entire active flank is involute — no trochoid
approximation. No profile shift (x=0).

## Parametric proof — wheel_od = 380 (rebuild check)

| Symbol | 370 build | 380 build |
|---|---|---|
| PCD_ring | 390.00 | 400.00 |
| z_ring | 156 | 160 |
| tip OD | 395.00 | 405.00 |
| root | 383.75 | 393.75 |
| jaw bore Ø | 371.6 | 381.6 |
| z_pinion (T4 must rebuild) | 26 | **27** |
| ratio | 6.000 | 5.926 (−1.2%) |
| center distance | 227.50 | **233.75** |
| extents over lugs | Ø436 | Ø446 |

## Split design (N_SEGMENTS)

- `N_SEGMENTS` default **4**. Joints on tooth centerlines at 0/90/180/270°;
  `z_ring % N_SEGMENTS == 0` asserted (156/4 = 39 teeth pitch per segment).
- **Mesh placement**: mount the pinion at a segment center (45° from every joint at neutral).
  Split joints must not carry the pinion mesh under load; with ±120° wheel travel a joint can
  pass through the mesh zone at low load only — keep assist loads near center off the joints.
- Segment bounding box (print-bed fit):
  - N=4 → ≈ 217×217 mm → fits 256 mm beds (default).
  - N=3 → ≈ 327×230 mm → needs ≥350 mm bed.
  - N=2 → ≈ 435×218 mm → needs ≥450 mm bed (the plan's "≥400 mm" is superseded by lug OD).
- Joint gap 1.5 mm per joint (shim space; total circumferential clamp take-up 4×1.5 = 6 mm
  ≈ 0.95 mm radial take-up on the rim pads).

## Bolted flange joints (laser-compatible: all holes axial/vertical)

- Each segment end carries an outward lug: radial R_PCD−5 → R_PCD+23 (190→218 mm default),
  tangential 18 mm from the joint face, full 12 mm face width.
- **8×M5 clearance holes (Ø5.5) per joint** — 4 per lug: radial rows R_PCD+4 / R_PCD+12
  (199/207), tangential columns 6.0 / 12.5 mm from joint plane.
- Edge distances (default build): row A inner 6.25, row B outer 8.25 (1.5d), columns 2.5/3.5,
  washer Ø10 fully supported on lug and strap.
- Joint closed by **2 fishplate straps** (top/bottom) per joint: 18(radial)×35(tangential)×3 mm,
  8×Ø5.5 matching holes; M5×25 bolts + washers + nuts (not modeled).
- Straps sit at z ∈ [6,9] and [−9,−6] — clear of the 12 mm mesh face. **T4 constraint**: pinion
  face must stay within z ±6 mm of the ring mid-plane or it will strike the straps.
- Teeth with centers within 22.25 mm tangential of a joint are absorbed into the lugs
  (5 teeth/joint, 20 total): 136 of 156 teeth stand (34 per segment). Documented trade:
  bolt land ≥ tooth continuity at joints.

## Rim clamping

- Padded jaws: ring ID at JAW_R = wheel_od/2 + 0.8; 3 pad pockets per segment
  (20 mm tangential × 1.2 mm deep × full face) hold 2.0 mm rubber/felt pads that stand
  0.8 mm proud onto the rim (PAD_T − POCKET_DEPTH).
- Shim-adjustable clamp band: shims at the 4 joint gaps set clamp preload; remove shims and
  torque M5 bolts to clamp down on the pads.
- **MEASURE-ME**: `wheel_od` (rim OD), rim cross-section diameter (strap/pad z-clearance),
  spoke clearance under lug radius (spokes must stay clear of r > JAW_R hardware).

## Deliverable roles

- Printed segments (`ring_gear_seg.step/.stl`): bench fit-check only (PETG/ASA, 6+ walls, 60%+ infill).
- Car part: laser-cut metal ring from `ring_gear.dxf` (full-ring profile: tooth outline + bore +
  32 flange holes; straps cut from the same sheet as nested rectangles).

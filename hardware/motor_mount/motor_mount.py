"""DRV lane-assist — adjustable NEMA17 motor mount + column-shroud reaction arm.

Two-part printed bracket (assembly exported as one compound):
  1. `motor_plate`   — horizontal 6 mm plate carrying the NEMA17 face pattern;
                       slotted M5 holes give radial mesh adjustment.
  2. `reaction_arm`  — bolted under the plate; drops clear of the rotating
                       wheel/ring and clamps the steering-column shroud.

Locked constants (`.omo/plans/2026-08-03-lane-assist.md` — do not re-derive):
  ring PCD 390 (z=156, m=2.5, OD 395), pinion PCD 65 (z=26, OD 70),
  center distance 227.5 mm, ratio 6:1, mesh adjust 227.5 +/- 3 mm,
  motor reaction torque ~0.4 Nm (wheel sees ~2.3 Nm through the 6:1 mesh).

Frame: Z up along the steering/column axis, origin on the wheel axis,
+X = radial mesh direction (pinion outboard of the ring). Shaft axis nominal
at (CENTER_DIST, 0). Plate occupies z 0..PLATE_T; ring-gear teeth live below
the plate around z -17..-7 (owned by T3; referenced here for clearance only).

Cross-check vs `hardware/reference/nema17.step` (step.parts
`stepper_motor_nema17_l0048_single_shaft`, sha256 162d862f...dbe88):
  frame 42.3 x 42.3 ...................... model agrees (bbox +/-21.15)
  4x M3 on 31.0 x 31.0, on-axis .......... model agrees (measured 31.0 x 31.0)
  shaft Ø5 ............................... model agrees (r=2.5)
  pilot boss Ø22 x ~2 .................... MODEL DISAGREES: reference boss is
                                           Ø17.77 x 3.38 tall. Recess here is
                                           Ø22.4 x 3.5 deep, which clears both
                                           the standard Ø22 pilot and the
                                           smaller reference boss. (Recess is a
                                           clearance feature; oversized is safe.)
"""

from build123d import *

# ---------------------------------------------------------------- parameters
# Locked gearing (plan) ------------------------------------------------------
CENTER_DIST = 227.5      # mm, pinion<->ring mesh center distance (LOCKED)
MESH_ADJ = 3.0           # mm, required radial adjust +/- (LOCKED -> 224.5..230.5)
PINION_OD = 70.0         # mm, pinion outside diameter (LOCKED z=26 m2.5)
RING_OD = 395.0          # mm, ring outside diameter (LOCKED z=156 m2.5)
RING_TOP_Z = -7.0        # ring teeth top, install stack reference (T3 owns ring)
WHEEL_BOTTOM_Z = -17.0   # conservative rotating-structure floor (MEASURE-ME on car)

# NEMA17 face (spec; cross-checked above) ------------------------------------
NEMA_FACE_SQ = 42.3      # mm frame square
NEMA_HOLE_SPACING = 31.0 # mm, 4x M3 square pattern
M3_CLEAR_D = 3.4         # mm, M3 clearance (cad skill default)
PILOT_RECESS_D = 22.4    # mm, clears standard Ø22.0/22.2 pilot boss
PILOT_RECESS_DEPTH = 3.5 # mm, swallows reference boss (3.38) and std pilot (~2)
SHAFT_CLEAR_D = 8.0      # mm, shaft through clearance (shaft Ø5)

# Plate ----------------------------------------------------------------------
PLATE_T = 6.0            # mm, bracket plate thickness (stiffness >> weight)
PLATE_X_IN = -29.5       # plate extent, local X (origin = shaft axis)
PLATE_X_OUT = 72.0
PLATE_HALF_W = 32.0
PLATE_CORNER_R = 2.0

# Mesh-adjust slots (plate) / fixed holes (arm) -------------------------------
SLOT_LEN = 13.0          # mm, slot overall length along radial X
SLOT_W = 5.5             # mm, M5 clearance width
M5_BOLT_D = 5.0          # mm, bolt shank (travel calc)
SLOT_XS = (45.0, 62.0)   # local-X slot centers (global 272.5 / 289.5, pitch 17 > SLOT_LEN)
SLOT_YS = (-18.0, 18.0)

# Reaction arm / shroud clamp -------------------------------------------------
# MEASURE-ME >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
# SHROUD_DIA: measure the steering-column shroud OD on the target car with
#   calipers; printed saddle scales from this. Default 60 mm is a guess.
# STANDOFF: vertical distance from plate underside (z=0) down to the shroud
#   CENTERLINE, with the bracket held at mesh position. Default 40 mm is a
#   guess. Wheel-hub dip below the rim plane must also be checked on the car.
# <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<
SHROUD_DIA = 60.0        # mm  MEASURE-ME
STANDOFF = 40.0          # mm  MEASURE-ME (plate underside -> shroud centerline)
SADDLE_CLEAR = 1.0       # mm, diametral clearance saddle<->shroud
ARM_T = 6.0              # mm, arm plate/web thickness
FLANGE_X = (268.0, 297.0)  # arm top flange extent (global X)
FLANGE_HALF_W = 25.0
DROP_WEB_X = (272.0, 288.0)  # outboard drop (clears pinion: 265.5 max edge)
RUN_WEB_TOP_Z = -20.0    # web top inboard of wheel (WHEEL_BOTTOM_Z - 3 clr)
RUN_BOT_Z = -46.0        # run bottom (also sets saddle/web proportions)
RUN_FLANGE_HALF_W = 20.0
BAND_SLOT_L = 14.0       # mm, SS band-clamp slot length (X)
BAND_SLOT_H = 3.5        # mm, SS band-clamp slot height (fits 12 mm band? no:
                         # slot is for the band's screw housing side; band
                         # itself threads around. Widen to taste / MEASURE-ME.)

# Derived --------------------------------------------------------------------
TRAVEL = SLOT_LEN - M5_BOLT_D                 # 9.0 mm total radial travel
CD_MIN = CENTER_DIST - TRAVEL / 2.0           # 223.0
CD_MAX = CENTER_DIST + TRAVEL / 2.0           # 232.0
NEED_MIN, NEED_MAX = CENTER_DIST - MESH_ADJ, CENTER_DIST + MESH_ADJ  # 224.5/230.5

# Source-level assertion: slot range must cover the locked adjust window.
assert CD_MIN <= NEED_MIN and CD_MAX >= NEED_MAX, (
    f"slot range {CD_MIN:.1f}..{CD_MAX:.1f} does not cover {NEED_MIN}..{NEED_MAX}"
)

print(f"[motor_mount] slot travel {TRAVEL:.1f} mm -> mesh center distance "
      f"{CD_MIN:.1f}..{CD_MAX:.1f} mm covers required {NEED_MIN:.1f}..{NEED_MAX:.1f} mm "
      f"(margin {CD_MIN - NEED_MIN:+.1f}/{CD_MAX - NEED_MAX:+.1f})")
print(f"[motor_mount] pinion clearance: flange inboard edge x={FLANGE_X[0]:.1f} vs "
      f"pinion max edge {NEED_MAX + PINION_OD/2:.1f} mm")
print(f"[motor_mount] MEASURE-ME: SHROUD_DIA={SHROUD_DIA:.1f} mm, STANDOFF={STANDOFF:.1f} mm")


# ---------------------------------------------------------------- plate (local frame: shaft axis = origin)
def build_motor_plate() -> Part:
    """Horizontal NEMA17 carrier plate. Local origin = shaft axis, X radial.

    Face pattern on TOP (motor side): 4x M3 clearance on 31 mm square,
    Ø22.4 x 3.5 pilot recess, Ø8 shaft through. 4x M5 slots (radial) give
    the mesh adjustment. Two top ribs outboard of the motor footprint
    stiffen the plate cantilever against mesh forces.
    """
    with BuildSketch(Plane.XY) as profile:
        with Locations(((PLATE_X_IN + PLATE_X_OUT) / 2.0, 0.0)):
            Rectangle(PLATE_X_OUT - PLATE_X_IN, 2.0 * PLATE_HALF_W)
        fillet(profile.vertices(), radius=PLATE_CORNER_R)
    plate = extrude(profile.sketch, amount=PLATE_T)

    # NEMA17 mounting pattern (through)
    hs = NEMA_HOLE_SPACING / 2.0
    for x in (-hs, hs):
        for y in (-hs, hs):
            plate -= Pos(x, y, PLATE_T / 2.0) * Cylinder(M3_CLEAR_D / 2.0, PLATE_T * 2.0)
    # pilot boss recess (blind, from motor side) + shaft through
    plate -= Pos(0, 0, PLATE_T - PILOT_RECESS_DEPTH / 2.0) * Cylinder(
        PILOT_RECESS_D / 2.0, PILOT_RECESS_DEPTH
    )
    plate -= Pos(0, 0, PLATE_T / 2.0) * Cylinder(SHAFT_CLEAR_D / 2.0, PLATE_T * 2.0)

    # 4x M5 adjustment slots, slot axis along radial X
    r = SLOT_W / 2.0
    run = SLOT_LEN - 2.0 * r
    for sx in SLOT_XS:
        for sy in SLOT_YS:
            plate -= Pos(sx, sy, PLATE_T / 2.0) * (
                Box(run, SLOT_W, PLATE_T * 2.0)
                + Pos(-run / 2.0, 0, 0) * Cylinder(r, PLATE_T * 2.0)
                + Pos(run / 2.0, 0, 0) * Cylinder(r, PLATE_T * 2.0)
            )

    # top stiffening ribs (clear motor footprint: |y| > 42.3/2)
    # NB: build123d Plane z_dir is the sketch NORMAL; z_dir=(0,-1,0) maps
    # sketch (a,b) -> world (a, y0, b), i.e. a vertical XZ workplane.
    tri = [(8.0, PLATE_T), (50.0, PLATE_T), (50.0, PLATE_T + 12.0)]
    for y0, amt in ((PLATE_HALF_W - 3.0, 6.0), (-(PLATE_HALF_W - 3.0), -6.0)):
        plane = Plane(origin=(0, y0, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
        with BuildSketch(plane) as sk:
            with BuildLine():
                Polyline(tri, close=True)
            make_face()
        plate += extrude(sk.sketch, amount=amt)

    plate.label = "motor_plate"
    plate.color = Color(0.30, 0.45, 0.70)
    return plate


# ---------------------------------------------------------------- reaction arm (global frame)
def build_reaction_arm() -> Part:
    """Torque reaction arm: top flange (fixed M5 holes) -> outboard drop web
    -> inboard run (below the rotating wheel) -> shroud saddle + band wings.

    All geometry below z=0; nothing inboard of RING_OD/2 rises above
    RUN_WEB_TOP_Z, keeping 3 mm clearance to the rotating wheel/ring.
    Print as modeled (saddle down) with a brim; no support required.
    """
    shroud_r = SHROUD_DIA / 2.0
    saddle_r = shroud_r + SADDLE_CLEAR / 2.0
    wall = ARM_T
    cl_z = -STANDOFF                       # shroud centerline z
    sad_top, sad_bot = cl_z + 12.0, cl_z - 12.0

    # top flange under the plate (bolted joint; fixed Ø5.5 holes)
    arm = Pos((FLANGE_X[0] + FLANGE_X[1]) / 2.0, 0, -ARM_T / 2.0) * Box(
        FLANGE_X[1] - FLANGE_X[0], 2.0 * FLANGE_HALF_W, ARM_T
    )
    for hx in SLOT_XS:
        for hy in SLOT_YS:
            arm -= Pos(CENTER_DIST + hx, hy, -ARM_T / 2.0) * Cylinder(2.75, ARM_T * 2.0)

    # vertical web: outboard full-height section + stepped inboard section
    arm += Pos((200.0 + DROP_WEB_X[1]) / 2.0, 0, RUN_BOT_Z / 2.0) * Box(
        DROP_WEB_X[1] - 200.0, ARM_T, -RUN_BOT_Z
    )
    arm += Pos((34.0 + 200.0) / 2.0, 0, (RUN_BOT_Z + RUN_WEB_TOP_Z) / 2.0) * Box(
        200.0 - 34.0, ARM_T, RUN_WEB_TOP_Z - RUN_BOT_Z
    )

    # bottom run flange, flared toward the yoke (resists tangential mesh force)
    with BuildSketch(Plane.XY.offset(RUN_BOT_Z)) as fl:
        with BuildLine():
            Polyline(
                [
                    (34.0, 33.0), (60.0, RUN_FLANGE_HALF_W),
                    (DROP_WEB_X[1], RUN_FLANGE_HALF_W), (DROP_WEB_X[1], -RUN_FLANGE_HALF_W),
                    (60.0, -RUN_FLANGE_HALF_W), (34.0, -33.0),
                ],
                close=True,
            )
        make_face()
    arm += extrude(fl.sketch, amount=ARM_T)

    # elbow gussets at the drop-web/run corner (vertical XZ workplane, as above)
    tri = [(250.0, -18.0), (DROP_WEB_X[1], -18.0), (DROP_WEB_X[1], RUN_BOT_Z + 6.0)]
    for y0, amt in ((3.0 + ARM_T, 6.0), (-(3.0 + ARM_T), -6.0)):
        plane = Plane(origin=(0, y0, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
        with BuildSketch(plane) as sk:
            with BuildLine():
                Polyline(tri, close=True)
            make_face()
        arm += extrude(sk.sketch, amount=amt)

    # shroud saddle: half-pipe opening toward +X (web side)
    saddle = Pos(0, 0, (sad_top + sad_bot) / 2.0) * Cylinder(saddle_r + wall, sad_top - sad_bot)
    saddle -= Pos(0, 0, (sad_top + sad_bot) / 2.0) * Cylinder(saddle_r, sad_top - sad_bot + 2.0)
    saddle -= Pos(19.0, 0, (sad_top + sad_bot) / 2.0) * Box(42.0, 2.0 * (saddle_r + wall), sad_top - sad_bot + 2.0)
    arm += saddle

    # band-clamp wings (2x horizontal slots each for SS band clamps, not modeled)
    for sgn in (1.0, -1.0):
        wing = Pos(17.5, sgn * (saddle_r - wall / 2.0), (sad_top + sad_bot) / 2.0) * Box(
            45.0, wall, sad_top - sad_bot
        )
        for bz in (cl_z + 6.5, cl_z - 6.5):
            wing -= Pos(15.0, sgn * (saddle_r - wall / 2.0), bz) * Box(
                BAND_SLOT_L, wall + 2.0, BAND_SLOT_H
            )
        arm += wing

    # yoke tying web + wings together
    arm += Pos(37.0, 0, (sad_top + sad_bot) / 2.0) * Box(ARM_T, 66.0, sad_top - sad_bot)

    arm.label = "reaction_arm"
    arm.color = Color(0.65, 0.65, 0.68)
    return arm


# ---------------------------------------------------------------- assembly
def gen_step() -> Compound:
    plate = Pos(CENTER_DIST, 0, 0) * build_motor_plate()
    arm = build_reaction_arm()
    assy = Compound(label="motor_mount", children=[plate, arm])
    return assy


if __name__ == "__main__":
    a = gen_step()
    export_step(a, "motor_mount.step")
    print("[motor_mount] wrote motor_mount.step (direct __main__ export)")

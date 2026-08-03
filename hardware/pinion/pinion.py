"""DRV lane-assist steering pinion + NEMA17 hub (task T4).

Locked gearing spec (.omo/plans/2026-08-03-lane-assist.md — do NOT re-derive):
  module m=2.5, pressure angle 20 deg, standard full-depth involute teeth
  pinion z=26 -> PCD 65 mm, OD 70 mm, root 58.75 mm
  ring gear z=156 -> PCD 390 mm, ratio 6.0:1, center distance 227.5 mm
  backlash allowance 0.15 mm, applied on tooth thickness
  (implemented here as pinion tooth thinning: circular tooth thickness
  at the PCD is pi*m/2 - 0.15 = 3.7770 mm)

Hub (NEMA17 shaft interface):
  Ø5 mm bore with D-flat (flat depth 0.5 mm -> flat-to-bore-back ~4.5 mm),
  hub OD 20 mm, two M4 grub-screw pockets at 90 deg to each other,
  pocket 1 radially on the D-flat (screw presses the flat), pocket 2 at 90 deg.
  Concentricity is the #1 risk (backlash budget 0.15 mm): teeth, hub and
  bore are ONE fused solid sharing the global Z axis, so bore-to-teeth
  coaxiality is guaranteed by construction, not by assembly.

Coordinate convention:
  bore/tooth axis = +Z; origin at the gear/hub interface plane (z=0).
  Gear teeth span z in [0, FACE_WIDTH]; hub boss spans z in [-HUB_LENGTH, 0].
  D-flat normal = +X (flat surface at x = +FLAT_X). Units: mm.

Print orientation: hub-end face down on the build plate -> teeth lie in the
XY plane (best involute accuracy from XY motion) and the bore prints
vertically (round). No supports needed.

Documented approximations (not part of the locked spec):
  - involute flanks are B-splines through 12 exact involute points per flank
    (sub-micron deviation at this module; FDM resolution is ~0.1 mm)
  - no trochoid root fillet: radial flank extension below the base circle,
    sharp root corners (FDM rounds them; low-speed assist torque)
  - bore clearance 0.10 mm on diameter for FDM slip fit (tune BORE_CLEARANCE)
  - grub pockets modeled at M4 tap-drill Ø3.3 mm; tap after printing or
    thread the grub screw directly into PETG/PLA
  - no bore-entry chamfer (first-layer squish acts as lead-in)
"""

import math

from build123d import (
    BuildLine,
    Box,
    CenterArc,
    Cylinder,
    Line,
    Pos,
    Rot,
    Spline,
    extrude,
    make_face,
)

# ---------------------------------------------------------------------------
# Locked constants (see .omo/plans/2026-08-03-lane-assist.md)
# ---------------------------------------------------------------------------
MODULE = 2.5  # m=2.5 mm
PRESSURE_ANGLE = math.radians(20.0)  # 20 deg PA
TEETH = 26  # z=26 -> PCD = m*z = 65 mm, OD = m*(z+2) = 70 mm, root = m*(z-2.5) = 58.75 mm
CENTER_DISTANCE = 227.5  # center distance 227.5 mm to ring gear (z=156, PCD 390, ratio 6.0:1)
BACKLASH = 0.15  # backlash allowance 0.15 mm on tooth thickness (pinion thinned)
FACE_WIDTH = 14.0  # ring gear face 12 mm; pinion 2 mm wider for mesh tolerance

# ---------------------------------------------------------------------------
# Hub parameters (NEMA17 Ø5 shaft with D-flat)
# ---------------------------------------------------------------------------
BORE_D = 5.0  # NEMA17 shaft Ø5 mm
FLAT_DEPTH = 0.5  # D-flat depth 0.5 mm -> flat-to-bore-back ~4.5 mm
BORE_CLEARANCE = 0.10  # diametral FDM slip-fit clearance
HUB_OD = 20.0  # hub OD 20 mm
HUB_LENGTH = 10.0  # boss length beyond the gear face
GRUB_TAP_D = 3.3  # M4 tap drill Ø3.3 mm
GRUB_Z = -HUB_LENGTH / 2.0  # pockets at mid-boss height

# ---------------------------------------------------------------------------
# Derived gear geometry
# ---------------------------------------------------------------------------
PITCH_R = MODULE * TEETH / 2.0  # 32.5 (PCD 65)
TIP_R = PITCH_R + MODULE  # 35.0 (OD 70)
ROOT_R = PITCH_R - 1.25 * MODULE  # 29.375 (root 58.75, standard dedendum)
BASE_R = PITCH_R * math.cos(PRESSURE_ANGLE)  # 30.5400
ANGULAR_PITCH = 2.0 * math.pi / TEETH

# circular tooth thickness at PCD minus backlash -> half-angle at PCD
TOOTH_T_PCD = math.pi * MODULE / 2.0 - BACKLASH  # 3.7770 mm
HALF_TOOTH_ANG = (TOOTH_T_PCD / 2.0) / PITCH_R

assert abs(2 * PITCH_R - 65.0) < 1e-9, "PCD must be 65 mm"
assert abs(2 * TIP_R - 70.0) < 1e-9, "OD must be 70 mm"
assert abs(2 * ROOT_R - 58.75) < 1e-9, "root must be 58.75 mm"
assert BASE_R > ROOT_R, "flank starts at base circle, radial extension to root"
assert CENTER_DISTANCE == (65.0 + 390.0) / 2.0, "center distance 227.5 locked"


def _inv(a: float) -> float:
    """Involute function inv(a) = tan(a) - a."""
    return math.tan(a) - a


def _flank_angle(r: float) -> float:
    """Angular offset of the involute flank from tooth center at radius r."""
    return HALF_TOOTH_ANG + _inv(PRESSURE_ANGLE) - _inv(math.acos(BASE_R / r))


_FLANK_N = 12  # spline samples per involute flank
_FLANK_RADII = [
    BASE_R + (TIP_R - BASE_R) * i / (_FLANK_N - 1) for i in range(_FLANK_N)
]
_HALF_TIP_ANG = _flank_angle(TIP_R)
_HALF_BASE_ANG = _flank_angle(BASE_R)  # also the root-corner angle (radial flank)

assert _HALF_TIP_ANG > 0.02, f"tip too pointed: {_HALF_TIP_ANG}"  # 0.0231 rad -> 1.6 mm tip


def _polar(r: float, a: float) -> tuple[float, float]:
    return (r * math.cos(a), r * math.sin(a))


def gen_step():
    """Build the fused pinion + hub solid (STEP-ready, labeled)."""
    # --- gear body: profile face extruded over the face width ---
    # 6 edges per tooth: radial Line, involute Spline, tip CenterArc,
    # involute Spline, radial Line, root CenterArc (origin-centered arcs).
    with BuildLine() as outline:
        for i in range(TEETH):
            a0 = i * ANGULAR_PITCH
            Line(_polar(ROOT_R, a0 + _HALF_BASE_ANG), _polar(BASE_R, a0 + _HALF_BASE_ANG))
            right = [_polar(r, a0 + _flank_angle(r)) for r in _FLANK_RADII]
            Spline(*right)
            CenterArc(
                (0, 0),
                TIP_R,
                math.degrees(a0 + _HALF_TIP_ANG),
                -math.degrees(2.0 * _HALF_TIP_ANG),
            )
            left = [_polar(r, a0 - _flank_angle(r)) for r in reversed(_FLANK_RADII)]
            Spline(*left)
            Line(left[-1], _polar(ROOT_R, a0 - _HALF_BASE_ANG))
            # root arc across the tooth space: from this tooth's left root
            # corner clockwise to the previous tooth's right root corner
            # (span = angular pitch - 2*half-base angle, negative = clockwise)
            CenterArc(
                (0, 0),
                ROOT_R,
                math.degrees(a0 - _HALF_BASE_ANG),
                -math.degrees(ANGULAR_PITCH - 2.0 * _HALF_BASE_ANG),
            )
    gear_face = make_face(outline.wires()[0])
    gear = extrude(gear_face, FACE_WIDTH)  # teeth span z in [0, FACE_WIDTH]

    # --- hub boss on the motor side (1 mm overlap into the gear body so the
    # fuse yields one solid; build123d Cylinder is center-aligned) ---
    boss = Pos(0, 0, (1.0 - HUB_LENGTH) / 2.0) * Cylinder(
        radius=HUB_OD / 2.0, height=HUB_LENGTH + 1.0
    )
    part = gear + boss

    # --- bore with D-flat: circle clipped by the flat plane at x = FLAT_X ---
    bore_r = (BORE_D + BORE_CLEARANCE) / 2.0  # 2.55
    flat_x = BORE_D / 2.0 - FLAT_DEPTH + BORE_CLEARANCE / 2.0  # 2.05 -> flat-to-back 4.6+clr
    tool_h = FACE_WIDTH + HUB_LENGTH + 2.0  # overshoot both ends
    tool_z = (FACE_WIDTH - HUB_LENGTH) / 2.0
    bore_cyl = Pos(0, 0, tool_z) * Cylinder(radius=bore_r, height=tool_h)
    seg_cut = Pos(flat_x + bore_r, 0, tool_z) * Box(2 * bore_r, 4 * bore_r, tool_h)
    part -= bore_cyl - seg_cut  # D-bore, flat normal +X

    # --- two M4 grub pockets at 90 deg: pocket 1 on the D-flat (+X), pocket 2 at +Y ---
    grub_len = HUB_OD / 2.0 + 2.0  # from inside the bore void through the hub wall
    grub_r = GRUB_TAP_D / 2.0
    pocket1 = Pos(HUB_OD / 4.0, 0, GRUB_Z) * Rot(0, 90, 0) * Cylinder(
        radius=grub_r, height=grub_len
    )
    pocket2 = Pos(0, HUB_OD / 4.0, GRUB_Z) * Rot(90, 0, 0) * Cylinder(
        radius=grub_r, height=grub_len
    )
    part -= pocket1 + pocket2

    part.label = "pinion"
    return part


if __name__ == "__main__":
    solid = gen_step()
    bb = solid.bounding_box()
    print(f"pinion: solids={len(solid.solids())}, volume={solid.volume:.1f} mm^3")
    print(
        f"bbox: {bb.size.X:.3f} x {bb.size.Y:.3f} x {bb.size.Z:.3f} mm "
        f"(expect 70.000 x ~69.9 x {FACE_WIDTH + HUB_LENGTH:.1f})"
    )
    print(f"tooth thickness @PCD: {TOOTH_T_PCD:.4f} mm (pi*m/2 - 0.15 backlash)")

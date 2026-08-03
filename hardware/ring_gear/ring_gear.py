"""Split ring gear for DIY low-speed steering assist (T3).

Involute spur ring gear that clamps around a steering wheel rim; NEMA17 + pinion
(sibling T4) drives it at ~6:1. Locked constants live in ../../GEARING.md and
.omo/plans/2026-08-03-lane-assist.md — do not re-derive.

CAD contract (cad skill):
    gen_step() -> full assembly Compound (N segments + joint straps)
    gen_dxf()  -> full-ring 2D profile for the laser-cut metal alternative

Sibling target ring_gear_seg.py exports ONE segment (the printable part).

Coordinate convention: origin at wheel/gear axis center; XY = wheel plane;
+Z = wheel axis; gear face centered on z=0 (z in [-FACE_W/2, +FACE_W/2]).

MEASURE-ME (user parameters):
    WHEEL_OD  — measure your steering wheel rim OD before printing (default 370).
                Override via env LAP_WHEEL_OD, e.g. `LAP_WHEEL_OD=380`.
    N_SEGMENTS — default 4 (fits 256 mm beds); env LAP_N_SEGMENTS.
    Also measure: rim cross-section diameter (pad/strap z-clearance) and spoke
    clearance under the lug radius before driving.
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, field

from build123d import (
    Box,
    Color,
    Edge,
    Face,
    Line,
    Plane,
    Pos,
    Rot,
    Solid,
    Spline,
    ThreePointArc,
    Wire,
    extrude,
)
from cadpy.assembly import AssemblyHelper

# ─── USER PARAMETERS ─────────────────────────────────────────────────────────
WHEEL_OD = float(os.environ.get("LAP_WHEEL_OD", "370.0"))  # MEASURE-ME: rim OD, mm
N_SEGMENTS = int(os.environ.get("LAP_N_SEGMENTS", "4"))

# ─── LOCKED CONSTANTS (GEARING.md / lane-assist plan — do not re-derive) ─────
MODULE = 2.5                 # gear module, mm
PRESSURE_ANGLE_DEG = 20.0    # full-depth involute
BAND_T = 10.0                # band radial thickness above rim, mm
FACE_W = 12.0                # gear face width, mm
BACKLASH = 0.15              # tooth-thickness thinning, mm

# ─── DESIGN PARAMETERS (split joint, clamp, pads) ────────────────────────────
JOINT_GAP = 1.5              # shim gap per joint, mm
LUG_T = 18.0                 # lug tangential length per side, mm
LUG_IN_REL = -5.0            # lug inner radius rel. pitch radius, mm
LUG_OUT_REL = 23.0           # lug outer radius rel. pitch radius, mm
HOLE_D = 5.5                 # M5 clearance, mm
HOLE_ROWS_REL = (4.0, 12.0)  # radial hole rows rel. pitch radius, mm
HOLE_COLS = (6.0, 12.5)      # tangential hole columns from joint plane, mm
STRAP_T = 3.0                # fishplate strap thickness, mm
STRAP_IN_REL = -1.0          # strap inner radius rel. pitch radius, mm
STRAP_OUT_REL = 17.0         # strap outer radius rel. pitch radius, mm
STRAP_HALF_W = 17.5          # strap half tangential width, mm
PAD_T = 2.0                  # rim pad thickness, mm
POCKET_DEPTH = 1.2           # pad pocket depth into jaw, mm
POCKET_W = 20.0              # pad pocket tangential width, mm
N_PADS_PER_SEG = 3
TOOTH_SKIP_T = 22.25         # teeth closer than this (tangential mm) to a joint
                             # are absorbed into the lug (see GEARING.md)
FLANK_PTS = 12               # involute stations per flank (true involute spline)


def _pol(r: float, deg: float) -> tuple[float, float]:
    a = math.radians(deg)
    return (r * math.cos(a), r * math.sin(a))


def _inv(a_rad: float) -> float:
    """Involute function inv(a) = tan(a) - a."""
    return math.tan(a_rad) - a_rad


@dataclass(frozen=True)
class GearParams:
    """All derived ring-gear dimensions (see GEARING.md formulas)."""

    wheel_od: float = WHEEL_OD
    n_segments: int = N_SEGMENTS
    module: float = MODULE
    pa_deg: float = PRESSURE_ANGLE_DEG
    band_t: float = BAND_T
    face_w: float = FACE_W
    backlash: float = BACKLASH
    joint_gap: float = JOINT_GAP
    lug_t: float = LUG_T
    hole_d: float = HOLE_D
    strap_t: float = STRAP_T
    pad_t: float = PAD_T
    pocket_depth: float = POCKET_DEPTH
    pocket_w: float = POCKET_W
    # derived (filled in __post_init__)
    pcd: float = field(init=False)
    z_ring: int = field(init=False)
    z_pinion: int = field(init=False)
    ratio: float = field(init=False)
    center: float = field(init=False)
    r_pcd: float = field(init=False)
    r_tip: float = field(init=False)
    r_root: float = field(init=False)
    r_base: float = field(init=False)
    jaw_r: float = field(init=False)
    pitch_deg: float = field(init=False)
    seg_deg: float = field(init=False)
    gamma: float = field(init=False)
    inv_p: float = field(init=False)
    r_lug_in: float = field(init=False)
    r_lug_out: float = field(init=False)
    lug_half_t: float = field(init=False)
    hole_rows: tuple = field(init=False)
    r_strap_in: float = field(init=False)
    r_strap_out: float = field(init=False)

    def __post_init__(self) -> None:
        s = object.__setattr__
        pcd_raw = self.wheel_od + 2 * self.band_t              # locked formula
        z_ring = round(pcd_raw / self.module)                  # locked formula
        pcd = self.module * z_ring                             # recompute from integer z
        z_pinion = round(z_ring / 6)                           # locked formula
        s(self, "z_ring", z_ring)
        s(self, "pcd", pcd)
        s(self, "z_pinion", z_pinion)
        s(self, "ratio", z_ring / z_pinion)
        s(self, "center", self.module * (z_ring + z_pinion) / 2)
        s(self, "r_pcd", pcd / 2)
        s(self, "r_tip", pcd / 2 + self.module)                # addendum 1.0 m
        s(self, "r_root", pcd / 2 - 1.25 * self.module)        # dedendum 1.25 m
        s(self, "r_base", pcd / 2 * math.cos(math.radians(self.pa_deg)))
        s(self, "jaw_r", self.wheel_od / 2 + self.pad_t - self.pocket_depth)
        s(self, "pitch_deg", 360.0 / z_ring)
        s(self, "seg_deg", 360.0 / self.n_segments)
        s(self, "gamma", (math.pi * self.module / 2 - self.backlash) / pcd)  # half-tooth angle @ pitch
        s(self, "inv_p", _inv(math.radians(self.pa_deg)))
        s(self, "r_lug_in", pcd / 2 + LUG_IN_REL)
        s(self, "r_lug_out", pcd / 2 + LUG_OUT_REL)
        s(self, "lug_half_t", self.joint_gap / 2 + self.lug_t)
        s(self, "hole_rows", tuple(pcd / 2 + d for d in HOLE_ROWS_REL))
        s(self, "r_strap_in", pcd / 2 + STRAP_IN_REL)
        s(self, "r_strap_out", pcd / 2 + STRAP_OUT_REL)

    @property
    def joint_angles(self) -> list[float]:
        return [i * self.seg_deg for i in range(self.n_segments)]

    def half_tooth_angle(self, r: float) -> float:
        """Half tooth-thickness angle (rad) of the involute flank at radius r."""
        return self.gamma + self.inv_p - _inv(math.acos(self.r_base / r))

    def validate(self) -> None:
        """Source-level assertions; fail fast on bad parameter combinations."""
        assert self.z_ring % self.n_segments == 0, "z_ring % N_SEGMENTS != 0 (joints must land on tooth centers)"
        assert self.n_segments in (2, 3, 4), "N_SEGMENTS 2..4 (bed size: see GEARING.md)"
        assert self.r_root > self.r_base, "root below base circle: flank would not be pure involute"
        assert self.jaw_r < self.r_lug_in, "jaw must clear lug inner radius"
        hr = sorted(self.hole_rows)
        assert hr[0] - self.hole_d / 2 - self.r_lug_in >= 2.0, "row A inner edge distance"
        assert self.r_lug_out - hr[-1] - self.hole_d / 2 >= 1.5 * self.hole_d, "row B outer edge distance < 1.5d"
        c = sorted(HOLE_COLS)
        assert c[0] - self.joint_gap / 2 - self.hole_d / 2 >= 2.0, "col gap-side edge distance"
        assert self.lug_half_t - c[-1] - self.hole_d / 2 >= 3.0, "col outer edge distance"
        assert self.r_tip + 0.25 * self.module <= self.r_lug_out, "lug must cover tooth tips at joints"


def kept_tooth_centers(gp: GearParams, lo_deg: float, hi_deg: float) -> list[float]:
    """Tooth center angles strictly inside (lo, hi), minus teeth absorbed by joint lugs."""
    out = []
    for k in range(gp.z_ring):
        c = k * gp.pitch_deg
        if not (lo_deg < c < hi_deg):
            continue
        d_joint = min(abs((c - j + 180) % 360 - 180) for j in gp.joint_angles)
        if gp.r_root * math.sin(math.radians(d_joint)) >= TOOTH_SKIP_T:
            out.append(c)
    return out


def _flank_points(gp: GearParams, center_deg: float, side: float) -> list[tuple[float, float]]:
    """True-involute flank stations root->tip at angle center + side*theta(r)."""
    pts = []
    for i in range(FLANK_PTS):
        r = gp.r_root + (gp.r_tip - gp.r_root) * i / (FLANK_PTS - 1)
        a = center_deg + side * math.degrees(gp.half_tooth_angle(r))
        pts.append(_pol(r, a))
    return pts


def _arc_mid(r: float, a0: float, a1: float) -> tuple[float, float]:
    return _pol(r, (a0 + a1) / 2)


def _tooth_edges(gp: GearParams, c: float) -> tuple[list, float, float]:
    """Edges for one tooth starting/ending on the root circle.

    Returns (edges, root_angle_start, root_angle_end) where start < c < end.
    """
    th_root = math.degrees(gp.half_tooth_angle(gp.r_root))
    th_tip = math.degrees(gp.half_tooth_angle(gp.r_tip))
    a_start, a_end = c - th_root, c + th_root
    right = _flank_points(gp, c, -1.0)          # root -> tip
    left = _flank_points(gp, c, +1.0)           # root -> tip
    edges = [
        Spline(right),
        ThreePointArc(right[-1], _pol(gp.r_tip, c), left[-1]),
        Spline(list(reversed(left))),           # tip -> root
    ]
    return edges, a_start, a_end


def _segment_wire(gp: GearParams) -> Wire:
    """Closed outer+end wire of segment 0 spanning (0, seg_deg) with flat gap faces."""
    tg = gp.joint_gap / 2
    jaw, rr = gp.jaw_r, gp.r_root
    # flat end faces at tangential offset tg from the two joint planes
    A = (math.sqrt(jaw * jaw - tg * tg), tg)          # jaw circle, joint-0 side
    B = (math.sqrt(rr * rr - tg * tg), tg)            # root circle, joint-0 side
    seg = gp.seg_deg
    # joint-1 side: face at constant tangential offset tg on the near side of joint seg
    u = _pol(1.0, seg)                                # joint radial dir
    v = (-u[1], u[0])                                 # joint tangent dir (CCW)
    C = (rr * u[0] - tg * v[0], rr * u[1] - tg * v[1])
    D = (jaw * u[0] - tg * v[0], jaw * u[1] - tg * v[1])

    edges: list = [Line(A, B)]
    cur_angle = math.degrees(math.atan2(B[1], B[0]))
    prev_pt = B
    for c in kept_tooth_centers(gp, 0.0, seg):
        tooth, a0, a1 = _tooth_edges(gp, c)
        root_start = _pol(rr, a0)
        edges.append(ThreePointArc(prev_pt, _arc_mid(rr, cur_angle, a0), root_start))
        edges.extend(tooth)
        prev_pt = _pol(rr, a1)
        cur_angle = a1
    end_angle = math.degrees(math.atan2(C[1], C[0]))
    edges.append(ThreePointArc(prev_pt, _arc_mid(rr, cur_angle, end_angle), C))
    edges.append(Line(C, D))
    edges.append(ThreePointArc(D, _pol(jaw, seg / 2), A))
    return Wire(edges)


def _lug(gp: GearParams, joint_deg: float, side: float) -> Solid:
    """Outward bolt flange at a joint; side=+1 places it CCW of the joint plane."""
    r_mid = (gp.r_lug_in + gp.r_lug_out) / 2
    t_mid = side * (gp.joint_gap / 2 + gp.lug_t / 2)
    u = _pol(1.0, joint_deg)
    v = (-u[1], u[0])
    cx, cy = r_mid * u[0] + t_mid * v[0], r_mid * u[1] + t_mid * v[1]
    box = Box(
        gp.r_lug_out - gp.r_lug_in,
        gp.lug_t,
        gp.face_w,
    )
    return box.moved(Pos(cx, cy, 0) * Rot(Z=joint_deg))


def _hole_points(gp: GearParams, joint_deg: float, side: float) -> list[tuple[float, float]]:
    u = _pol(1.0, joint_deg)
    v = (-u[1], u[0])
    pts = []
    for r in gp.hole_rows:
        for t in HOLE_COLS:
            tt = side * t
            pts.append((r * u[0] + tt * v[0], r * u[1] + tt * v[1]))
    return pts


def build_segment(gp: GearParams | None = None) -> Solid:
    """One ring segment (the printable part): toothed arc + 2 lugs + holes + pad pockets."""
    gp = gp or GearParams()
    gp.validate()
    face = Face(_segment_wire(gp))
    bore = Face(Wire([Edge.make_circle(gp.jaw_r)]))
    solid = extrude(face - bore, amount=gp.face_w).moved(Pos(0, 0, -gp.face_w / 2))

    # bolt flanges: +side of joint 0, -side of joint seg_deg (this segment's two ends)
    solid = solid + _lug(gp, 0.0, +1.0) + _lug(gp, gp.seg_deg, -1.0)

    # M5 clearance holes through both lugs (axial/vertical — laser-cuttable pattern)
    cutters = []
    for joint, side in ((0.0, +1.0), (gp.seg_deg, -1.0)):
        for x, y in _hole_points(gp, joint, side):
            cutters.append(Solid.make_cylinder(gp.hole_d / 2, gp.face_w + 4, Plane((x, y, -gp.face_w / 2 - 2))))
    for c in cutters:
        solid = solid - c

    # rim-pad pockets on the jaw face (3 per segment, full face width)
    for i in range(N_PADS_PER_SEG):
        phi = gp.seg_deg * (i + 1) / (N_PADS_PER_SEG + 1)
        x, y = _pol(gp.jaw_r, phi)
        pocket = Box(2 * gp.pocket_depth, gp.pocket_w, gp.face_w + 2).moved(
            Pos(x, y, 0) * Rot(Z=phi)
        )
        solid = solid - pocket

    assert solid.is_valid, "segment solid failed OCCT validity check"
    assert len(solid.solids()) == 1, "segment fragmented into multiple solids"
    solid.label = "ring_seg"
    return solid


def build_strap(gp: GearParams | None = None, top: bool = True) -> Solid:
    """Fishplate joint strap (top or bottom face) at joint 0 with 8xM5 holes."""
    gp = gp or GearParams()
    z0 = gp.face_w / 2 if top else -gp.face_w / 2 - gp.strap_t
    r_mid = (gp.r_strap_in + gp.r_strap_out) / 2
    plate = Box(gp.r_strap_out - gp.r_strap_in, 2 * STRAP_HALF_W, gp.strap_t).moved(
        Pos(r_mid, 0, z0 + gp.strap_t / 2)
    )
    for side in (+1.0, -1.0):
        for x, y in _hole_points(gp, 0.0, side):
            plate = plate - Solid.make_cylinder(
                gp.hole_d / 2, gp.strap_t + 2, Plane((x, y, z0 - 1))
            )
    assert plate.is_valid, "strap solid failed OCCT validity check"
    plate.label = "strap_top" if top else "strap_bottom"
    return plate


def build_assembly(gp: GearParams | None = None):
    """Full ring: N segments rotated into place + 2 straps per joint."""
    gp = gp or GearParams()
    gp.validate()
    seg = build_segment(gp)
    strap_top = build_strap(gp, top=True)
    strap_bot = build_strap(gp, top=False)
    seg_colors = (Color("#4f81bd"), Color("#7f9fc9"))
    asm = AssemblyHelper("ring_gear_asm")
    for i in range(gp.n_segments):
        placed = seg.moved(Rot(Z=i * gp.seg_deg))
        asm.add(placed, "seg", i, color=seg_colors[i % 2])
    for j, ang in enumerate(gp.joint_angles):
        asm.add(strap_top.moved(Rot(Z=ang)), "strap_top", f"j{j}", color=Color("#c0504d"))
        asm.add(strap_bot.moved(Rot(Z=ang)), "strap_bottom", f"j{j}", color=Color("#9d4442"))
    return asm.compound()


def gen_step():
    """cad skill entry point: full ring-gear assembly (all segments + straps)."""
    return build_assembly()


# ─── DXF (full-ring 2D profile for the laser-cut metal alternative) ──────────


def _sample_arc(r: float, a0: float, a1: float, step_deg: float = 1.0) -> list[tuple[float, float]]:
    n = max(2, math.ceil(abs(a1 - a0) / step_deg) + 1)
    return [_pol(r, a0 + (a1 - a0) * i / (n - 1)) for i in range(n)]


def full_ring_outline(gp: GearParams) -> list[tuple[float, float]]:
    """CCW outer boundary of the full ring (teeth + lug pads), no duplicate closure."""
    pts: list[tuple[float, float]] = []
    a_lug_root = math.degrees(math.asin(gp.lug_half_t / gp.r_root))
    a_lug_tip = math.degrees(math.asin(gp.lug_half_t / gp.r_lug_out))
    seg = gp.seg_deg
    for j in gp.joint_angles:
        # lug tip arc across the joint (CCW: from -side to +side)
        pts.extend(_sample_arc(gp.r_lug_out, j - a_lug_tip, j + a_lug_tip))
        # line in to root circle on the +side
        pts.append(_pol(gp.r_root, j + a_lug_root))
        # root arc + teeth up to the next joint's -side lug edge
        cur = j + a_lug_root
        for c in kept_tooth_centers(gp, j, j + seg):
            th_root = math.degrees(gp.half_tooth_angle(gp.r_root))
            th_tip = math.degrees(gp.half_tooth_angle(gp.r_tip))
            pts.extend(_sample_arc(gp.r_root, cur, c - th_root))
            pts.extend(_flank_points(gp, c, -1.0))
            pts.extend(_sample_arc(gp.r_tip, c - th_tip, c + th_tip, step_deg=0.2))
            pts.extend(reversed(_flank_points(gp, c, +1.0)))
            cur = c + th_root
        pts.extend(_sample_arc(gp.r_root, cur, j + seg - a_lug_root))
        # line out to the next joint's lug tip arc start (-side)
        pts.append(_pol(gp.r_lug_out, j + seg - a_lug_tip))
    return pts


def gen_dxf():
    """dxf skill entry point: full-ring profile (teeth + lugs), bore, 32 flange holes."""
    import ezdxf

    gp = GearParams()
    gp.validate()
    doc = ezdxf.new("R2010")
    doc.units = ezdxf.units.MM
    doc.layers.add("CUT", color=7)        # laser cut: outline + bore
    doc.layers.add("HOLES", color=1)      # laser cut: M5 clearance holes
    doc.layers.add("REFERENCE", color=8)  # construction only — do not cut
    msp = doc.modelspace()

    msp.add_lwpolyline(full_ring_outline(gp), close=True, dxfattribs={"layer": "CUT"})
    msp.add_circle((0, 0), gp.jaw_r, dxfattribs={"layer": "CUT"})

    holes = 0
    for j in gp.joint_angles:
        for side in (+1.0, -1.0):
            for x, y in _hole_points(gp, j, side):
                msp.add_circle((x, y), gp.hole_d / 2, dxfattribs={"layer": "HOLES"})
                holes += 1

    msp.add_circle((0, 0), gp.r_tip, dxfattribs={"layer": "REFERENCE"})
    msp.add_circle((0, 0), gp.r_pcd, dxfattribs={"layer": "REFERENCE"})
    for j in gp.joint_angles:
        msp.add_line((0, 0), _pol(gp.r_lug_out + 5, j), dxfattribs={"layer": "REFERENCE"})
    msp.add_text(
        f"DRV split ring gear: m={gp.module} z={gp.z_ring} PCD={gp.pcd} "
        f"OD={2*gp.r_tip} holes={holes}; REFERENCE layer = do-not-cut",
        dxfattribs={"layer": "REFERENCE", "height": 5.0},
    ).set_placement((-gp.r_lug_out, -gp.r_lug_out - 10))
    return doc


# ─── parametric proof helper: `python ring_gear.py` prints derived dims ───────
if __name__ == "__main__":
    gp = GearParams()
    gp.validate()
    print(f"wheel_od      {gp.wheel_od:9.2f}  (MEASURE-ME; env LAP_WHEEL_OD)")
    print(f"N_SEGMENTS    {gp.n_segments:9d}")
    print(f"PCD_ring      {gp.pcd:9.2f}  = wheel_od + 2*BAND_T")
    print(f"z_ring        {gp.z_ring:9d}")
    print(f"tip OD        {2*gp.r_tip:9.2f}")
    print(f"root          {2*gp.r_root:9.2f}")
    print(f"base circle   {2*gp.r_base:9.3f}")
    print(f"jaw bore      {2*gp.jaw_r:9.2f}")
    print(f"z_pinion      {gp.z_pinion:9d}  (T4 must match)")
    print(f"ratio         {gp.ratio:9.3f}")
    print(f"center        {gp.center:9.2f}")
    print(f"lug OD        {2*gp.r_lug_out:9.2f}")
    kept = kept_tooth_centers(gp, 0.0, gp.seg_deg)
    print(f"teeth/segment {len(kept):9d}  ({gp.n_segments*len(kept)} standing of {gp.z_ring})")
    seg = build_segment(gp)
    bb = seg.bounding_box()
    print(f"segment bbox  {bb.max.X-bb.min.X:8.1f} x {bb.max.Y-bb.min.Y:8.1f} x {bb.max.Z-bb.min.Z:.1f} mm")
    print(f"segment vol   {seg.volume/1000:9.1f} cm^3")

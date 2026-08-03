"""DRV lane-assist dashboard controls enclosure.

Box + snap/screw lid housing the dashboard controls:
  - e-stop mushroom button  (Ø22 mm panel hole, most prominent, front-center)
  - engage slide switch      (13 x 19.5 mm SS-12D00-class cutout)
  - 2 x status LEDs          (Ø5 mm holes)
  - buzzer                   (Ø12 mm hole + sound ports)

Coordinate convention:
  Origin: center of box footprint on the bottom face (Z = 0).
  XY: main base plane; +X across width, +Y toward the driver (front).
  +Z: up (lid sits on top).

Units: mm. Wall 2.4 mm, corner fillets, 4 x M3 lid screw bosses.
"""

from build123d import (
    Align,
    Axis,
    Box,
    BuildPart,
    Cylinder,
    Locations,
    fillet,
    Location,
    Solid,
)
from cadpy.assembly import AssemblyHelper

# ---------------------------------------------------------------------------
# Parameters
# ---------------------------------------------------------------------------
# Interior volume
interior_width = 120.0
interior_depth = 80.0
interior_height = 40.0

# Walls / lid
wall = 2.4
lid_thickness = 3.0
corner_fillet = 4.0

# Screw bosses (M3 clearance)
boss_radius = 5.0
screw_d = 3.4
boss_inset = 5.0  # boss center inset from inner wall

# Lid cutouts
e_stop_d = 22.0
switch_w = 13.0
switch_l = 19.5
led_d = 5.0
buzzer_d = 12.0
port_d = 2.0
port_ring_r = 8.0
n_ports = 6

# Derived exterior dimensions
W = interior_width + 2 * wall
D = interior_depth + 2 * wall
H = interior_height + wall  # bottom wall + interior height

# Boss centers (touching inner walls at the four corners)
bx = W / 2 - wall - boss_radius
by = D / 2 - wall - boss_radius
boss_centers = [(bx, by), (-bx, by), (bx, -by), (-bx, -by)]

# Lid cutout positions (XY, same frame as box)
e_stop_pos = (0.0, 24.0)      # front-center, most prominent
buzzer_pos = (0.0, 0.0)       # center
switch_pos = (0.0, -20.0)     # rear-center
led_positions = [(-20.0, -30.0), (20.0, -30.0)]


def make_box() -> Solid:
    """Open-top box with 4 corner M3 screw bosses (bottom on Z = 0)."""
    with BuildPart() as box:
        # Outer shell: Z 0..H
        Box(W, D, H, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Inner cavity: Z wall..H (open top, bottom wall thickness = wall)
        with Locations((0, 0, wall)):
            Box(
                W - 2 * wall,
                D - 2 * wall,
                H - wall,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
        # Corner screw bosses: Z 0..interior_height
        for cx, cy in boss_centers:
            with Locations((cx, cy, 0)):
                Cylinder(
                    boss_radius,
                    interior_height,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )
        # M3 clearance holes through the bosses: Z 0..H
        for cx, cy in boss_centers:
            with Locations((cx, cy, 0)):
                Cylinder(
                    screw_d / 2, H, align=(Align.CENTER, Align.CENTER, Align.MIN)
                )
        # Corner fillets on the outer vertical edges
        fillet(box.edges().filter_by(Axis.Z), radius=corner_fillet)
    return box.part


def make_lid() -> Solid:
    """Lid plate with control cutouts and M3 screw holes."""
    with BuildPart() as lid:
        Box(W, D, lid_thickness)
        # e-stop mushroom panel hole
        with Locations(e_stop_pos):
            Cylinder(e_stop_d / 2, lid_thickness + 1)
        # buzzer hole
        with Locations(buzzer_pos):
            Cylinder(buzzer_d / 2, lid_thickness + 1)
        # buzzer sound ports (ring around the buzzer hole)
        import math

        for i in range(n_ports):
            ang = math.radians(i * (360.0 / n_ports))
            px = buzzer_pos[0] + port_ring_r * math.cos(ang)
            py = buzzer_pos[1] + port_ring_r * math.sin(ang)
            with Locations((px, py, 0)):
                Cylinder(port_d / 2, lid_thickness + 1)
        # slide switch cutout
        with Locations(switch_pos):
            Box(switch_w, switch_l, lid_thickness + 1)
        # LED holes
        for lx, ly in led_positions:
            with Locations((lx, ly, 0)):
                Cylinder(led_d / 2, lid_thickness + 1)
        # M3 screw holes
        for cx, cy in boss_centers:
            with Locations((cx, cy, 0)):
                Cylinder(screw_d / 2, lid_thickness + 1)
    return lid.part


def gen_step():
    """Assemble the box (fixed) with the lid seated on top."""
    asm = AssemblyHelper("controls_enclosure")
    box = asm.add(make_box(), "box")
    lid = asm.add(make_lid(), "lid")

    box_rim = asm.rigid_frame(box, "rim", Location((0, 0, H)))
    lid_underside = asm.rigid_frame(
        lid, "underside", Location((0, 0, -lid_thickness / 2))
    )
    asm.face_to_face(box_rim, lid_underside, offset=0.0)
    return asm.build()


if __name__ == "__main__":
    shape = gen_step()
    print(f"Generated: {shape}")

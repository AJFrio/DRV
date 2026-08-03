"""Fit-check compound: motor_mount assembly + reference NEMA17 on the plate face.

Reference: hardware/reference/nema17.step (step.parts
stepper_motor_nema17_l0048_single_shaft, sha256 162d862f...dbe88).
Model frame: shaft axis at origin, mounting face at local z=48, body below.
Placed flipped (shaft down through the plate) with the face on the plate top
(z=6) and the axis at the nominal mesh station (CENTER_DIST, 0).
"""

from pathlib import Path

from build123d import *

from motor_mount import CENTER_DIST, gen_step as mount_step

NEMA17_STEP = Path(__file__).resolve().parent.parent / "reference" / "nema17.step"


def gen_step() -> Compound:
    mount = mount_step()
    nema = import_step(str(NEMA17_STEP))
    nema = nema.moved(Location((CENTER_DIST, 0.0, 54.0), (1, 0, 0), 180))
    nema.label = "nema17_reference"
    nema.color = Color(0.85, 0.55, 0.20)
    return Compound(label="motor_mount_fitcheck", children=[mount, nema])


if __name__ == "__main__":
    export_step(gen_step(), "fitcheck.step")
    print("[fitcheck] wrote fitcheck.step")

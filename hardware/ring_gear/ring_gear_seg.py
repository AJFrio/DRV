"""Single ring-gear segment (the printable part) — sibling target of ring_gear.py.

Exports ONE segment of the split ring gear as a standalone STEP (+ STL sidecar).
All geometry is defined in ring_gear.py; this file is only the cad-skill entry
point for the segment target so `scripts/step` can infer kind=part from the
returned Solid.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from ring_gear import GearParams, build_segment  # noqa: E402


def gen_step():
    """cad skill entry point: one printable ring segment (Solid)."""
    return build_segment(GearParams())

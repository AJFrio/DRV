"""Repo-root pytest bootstrap.

The repo uses PEP 420 namespace packages (no ``__init__.py`` in ``software/``,
``software/protocol/``, or ``software/vision/``). Putting the repo root on
``sys.path`` makes ``from software.protocol import lap_proto`` importable from
tests and from ``lane_assist``; putting ``software/vision`` on ``sys.path``
makes ``lane_assist`` itself importable (same view as running
``python -m lane_assist.cli`` from ``software/vision/``).
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
VISION = ROOT / "software" / "vision"

for _path in (str(ROOT), str(VISION)):
    if _path not in sys.path:
        sys.path.insert(0, _path)

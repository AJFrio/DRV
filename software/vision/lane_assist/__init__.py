"""lane_assist — classical-OpenCV lane detection -> LAP serial setpoints.

Pi 5 vision node of the DRV steering-only lane assist (<10 mph, bench +
closed lot). The Arduino Mega closes the steering loop locally; this package's
job is a smooth, correct, low-latency SETPOINT stream, not high-rate control.
"""

import sys
from pathlib import Path

# The repo uses PEP 420 namespace packages: software/ and software/protocol/
# carry no __init__.py (protocol is another task's contract). Putting the repo
# root on sys.path here makes `from software.protocol import lap_proto` work
# when running `python -m lane_assist.cli` from any cwd.
_REPO_ROOT = Path(__file__).resolve().parents[3]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

__version__ = "0.1.0"

import sys
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_SRC = PACKAGE_ROOT.parent

# Supervision holds the cable hold rule the API imports (iii_drone_supervision.cable_hold).
for candidate in [PACKAGE_ROOT, WORKSPACE_SRC / "III-Drone-Contracts", WORKSPACE_SRC / "III-Drone-Supervision"]:
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

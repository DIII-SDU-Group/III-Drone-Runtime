"""``iii_drone_contracts.requester``, loaded by file (docs/flight-data.md "Requests").

The daemon client runs in the III CLI on the runtime host, whose Python may
lack pydantic and so the Contracts package; the requester module is standard
library only, so it is loaded by its file like the CLI loads
``lifecycle_text``. ``None`` when it is not found: the requests then go
without a requester and the daemon names the socket peer.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path
import sys
from types import ModuleType

NAME = "iii_drone_contracts.requester"


def _candidates() -> list[Path]:
    relative = Path("iii_drone_contracts") / "requester.py"
    found = [Path(entry or ".") / relative for entry in sys.path]
    try:
        spec = importlib.util.find_spec("iii_drone_contracts")
    except (ImportError, ValueError):  # silent: not installed; the paths below stand in
        spec = None
    for location in (spec.submodule_search_locations or []) if spec is not None else []:
        found.append(Path(location) / "requester.py")
    # The workspace's source tree (src/III-Drone-Runtime/iii_drone_runtime/daemon/).
    found.append(Path(__file__).resolve().parents[3] / "III-Drone-Contracts" / relative)
    return found


def load() -> ModuleType | None:
    module = sys.modules.get(NAME)
    if module is not None:
        return module
    path = next((candidate for candidate in _candidates() if candidate.is_file()), None)
    if path is None:
        return None
    spec = importlib.util.spec_from_file_location(NAME, path)
    if spec is None or spec.loader is None:
        return None
    module = importlib.util.module_from_spec(spec)
    sys.modules[NAME] = module
    try:
        spec.loader.exec_module(module)
    except Exception:  # silent: an unreadable module leaves requests without a requester
        sys.modules.pop(NAME, None)
        return None
    return module

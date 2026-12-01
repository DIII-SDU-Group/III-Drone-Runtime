"""Where flight data lives on the runtime host.

All flight data is kept in one tree per runtime profile that mirrors the
ground computer's ``flight-data/`` (where ``iii rosbag pull`` and
``iii px4 log pull`` copy it to)::

    /home/iii/ws/flight-data/<profile>/rosbags/    flight-recorder recordings
    /home/iii/ws/flight-data/<profile>/px4-logs/   PX4 flight logs (ULog)
    /home/iii/ws/flight-data/<profile>/logs/

The profile is always the runtime's own profile, never a setting. On the Pi
``/home/iii/ws`` is the workspace; in the SIM devcontainer it is the host's
checkout, so SIM data lands directly in the checkout's ``flight-data/sim/``.
"""

from __future__ import annotations

import os
from pathlib import Path

FLIGHT_DATA_ROOT = "/home/iii/ws/flight-data"
ROSBAGS = "rosbags"
PX4_LOGS = "px4-logs"
LOGS = "logs"

# Runtime profile -> flight-data folder (the ground computer's profile names).
_PROFILE_DIRECTORIES = {
    "sim": "sim",
    "simulation": "sim",
    "hil": "hil",
    "opti_track": "opti_track",
    "real": "real",
}


def profile_directory_name(profile: str | None) -> str | None:
    """The flight-data folder of a runtime profile; None for an unknown one."""
    return _PROFILE_DIRECTORIES.get((profile or "").strip().lower())


def flight_data_directory(
    profile: str | None, kind: str, *, root: str | os.PathLike[str] = FLIGHT_DATA_ROOT
) -> Path | None:
    """``<root>/<profile>/<kind>``, or None when the profile is unknown."""
    name = profile_directory_name(profile)
    if name is None:
        return None
    return Path(root) / name / kind


def free_space_bytes(path: str | os.PathLike[str] | None) -> int | None:
    """Free bytes on the filesystem that holds ``path`` (or would hold it)."""
    if path is None:
        return None
    current = Path(path)
    while True:
        try:
            stats = os.statvfs(current)
        except OSError:
            if current.parent == current:
                return None
            current = current.parent
            continue
        return stats.f_bavail * stats.f_frsize

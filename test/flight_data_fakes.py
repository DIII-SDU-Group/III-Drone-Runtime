"""The system daemon's flight data status, for tests."""

from __future__ import annotations

import copy
from pathlib import Path

from iii_drone_runtime.api.flight_data import FlightTree
from iii_drone_runtime.api.flight_data_monitor import FlightDataMonitor

FLIGHT_ID = "2026-12-02_14-02-10Z"


def daemon_flight_data(root: str = "/nonexistent/flight-data", profile: str = "opti_track", **overrides) -> dict:
    """A daemon ``flight_data`` object: an open flight on the ground,
    recording, PX4 link up, no PX4 log downloading, plenty of space."""
    status = {
        "root": root,
        "profile": profile,
        "flight": {
            "id": FLIGHT_ID,
            "dir": f"{root}/{profile}/2026-12-02/{FLIGHT_ID}",
            "started_at": "2026-12-02T14:02:10Z",
            "start_reason": "iii_boot",
            "armed": False,
            "in_air": False,
            "takeoffs": 0,
            "airborne_seconds": 0.0,
            "missions": [],
            "mission_active": False,
            "mission_id": None,
            "custom_operation_active": False,
            "gripper_closed": None,
            "cut_hold": None,
            "flown": False,
        },
        "recording": {
            "active": True,
            "pid": 4242,
            "bag_dir": f"{root}/{profile}/2026-12-02/{FLIGHT_ID}/rosbag",
            "size_bytes": 1024,
            "topic_count": 31,
            "started_at": "2026-12-02T14:02:11Z",
            "error": None,
        },
        "px4_link": {"connected": True, "armed": False, "in_air": False, "landed_state": "on_ground", "error": None},
        "px4_log": {
            "state": "idle",
            "blocking": False,
            "file": None,
            "flight_id": None,
            "size_bytes": None,
            "progress": None,
            "eta_seconds": None,
            "pending_count": 0,
            "pending_bytes": 0,
            "missing_count": 0,
            "unattributed_count": 0,
            "request": None,
            "sd_card": None,
            "at_risk": [],
            "warning": None,
            "last_listed_at": None,
            "last_pulled": None,
            "arming_lock": {"engaged": False, "acknowledged": False, "detail": "released"},
            "last_error": None,
            "detail": None,
        },
        "storage": {
            "used_bytes": 1 << 30,
            "budget_bytes": 40_000_000_000,
            "min_free_bytes": 15_000_000_000,
            "free_bytes": 50_000_000_000,
        },
    }
    for key, value in overrides.items():
        if isinstance(value, dict) and isinstance(status.get(key), dict):
            status[key] = {**status[key], **value}
        else:
            status[key] = value
    return status


def blocking_px4_log(**overrides) -> dict:
    return {
        "state": "downloading",
        "blocking": True,
        "file": "2026-12-02_14-03-01Z.ulg",
        "flight_id": FLIGHT_ID,
        "size_bytes": 16_000_000,
        "progress": 0.4,
        "eta_seconds": 42.0,
        "pending_count": 3,
        **overrides,
    }


class DaemonFlightData:
    """A settable daemon ``flight_data_status`` reader."""

    def __init__(self, status: dict | None = None, error: str | None = None):
        self.status = copy.deepcopy(status) if status is not None else daemon_flight_data()
        self.error = error
        self.reads = 0

    def __call__(self) -> dict:
        self.reads += 1
        if self.error:
            raise RuntimeError(self.error)
        return copy.deepcopy(self.status)


def flight_data_monitor(status: dict | None = None, *, events: list | None = None, root: str | Path | None = None, **kwargs):
    reader = kwargs.pop("reader", None) or DaemonFlightData(status)
    tree_root = root or reader.status.get("root") or "/nonexistent/flight-data"
    monitor = FlightDataMonitor(
        status_reader=reader,
        tree=FlightTree(root=tree_root, profile=reader.status.get("profile")),
        event=(lambda *event: events.append(event)) if events is not None else None,
        **kwargs,
    )
    monitor.reader = reader
    return monitor

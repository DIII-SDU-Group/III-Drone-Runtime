"""The cable hold: read-only evidence that the aircraft may hang on the cable.

A perched aircraft hangs disarmed under the power line, held only by the
magnetic gripper, and PX4 reports it disarmed and landed. The payload state
names the evidence (``latest["cable_hold_reason"]``), and the GUI's Payload
page and dashboard card show it beside the gripper. It refuses nothing:
restarts, reboots, deployments and the GUI's gripper commands go ahead
whatever it says (docs/charger-gripper-safety.md). A restart is safe because
the charger/gripper node adopts the board's state on start-up and never sends
OPEN by itself.

The evidence comes from the Runtime API's own caches:

- the gripper board reports CLOSED (latched) in a frame at most
  ``GRIPPER_STATUS_MAX_AGE_S`` old (``PayloadStatusCache``; the board reports
  at 1 Hz, so one late frame is tolerated);
- Core's combined drone awareness reports the aircraft on the cable, fresh
  (``DroneAwarenessCache``);
- a cable mission mode (``CABLE_MISSION_MODES``) is active or runs its tree,
  fresh (``MissionStatusCache.active_mode_key``).

Evidence that is missing or stale adds nothing. The payload state uses the
gripper freshness rules here too (``gripper_closed``, ``gripper_known_open``,
``gripper_status_label``).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Callable, Iterable, Mapping

GRIPPER_STATUS_OPEN = 0
GRIPPER_STATUS_CLOSED = 1
GRIPPER_STATUS_MAX_AGE_S = 2.5          # board at 1 Hz: one late frame
CABLE_MISSION_MODES = frozenset({"reach_cable", "cable_charging", "leave_cable"})


@dataclass(frozen=True)
class CableHoldInputs:
    gripper_status: int | None = None          # board GripperStatus value
    gripper_status_age_s: float | None = None
    on_cable: bool | None = None               # Core awareness drone_location == ON_CABLE (fresh)
    active_mission_mode: str | None = None     # mode_key of the active / tree-running mission mode


def _fresh(inputs: CableHoldInputs) -> bool:
    age = inputs.gripper_status_age_s
    if inputs.gripper_status is None or age is None:
        return False
    try:
        age = float(age)
    except (TypeError, ValueError):  # silent: not a valid value; the fallback stands in
        return False
    # A negative age is "no frame" (-1 in the messages); NaN is never fresh.
    return math.isfinite(age) and 0.0 <= age <= GRIPPER_STATUS_MAX_AGE_S


def gripper_closed(inputs: CableHoldInputs) -> bool:
    """The board reports CLOSED (latched) in a fresh frame."""
    return _fresh(inputs) and int(inputs.gripper_status) == GRIPPER_STATUS_CLOSED  # type: ignore[arg-type]


def gripper_known_open(inputs: CableHoldInputs) -> bool:
    """The board reports OPEN in a fresh frame."""
    return _fresh(inputs) and int(inputs.gripper_status) == GRIPPER_STATUS_OPEN  # type: ignore[arg-type]


def gripper_status_label(inputs: CableHoldInputs) -> str:
    """``open`` / ``closed`` while fresh, else ``unknown``."""
    if gripper_closed(inputs):
        return "closed"
    if gripper_known_open(inputs):
        return "open"
    return "unknown"


def cable_hold_reason(inputs: CableHoldInputs) -> str | None:
    """The evidence that the aircraft may hang on the cable now, or None."""
    reasons: list[str] = []
    if gripper_closed(inputs):
        reasons.append("the gripper reports CLOSED (latched)")
    if inputs.on_cable is True:
        reasons.append("Core reports the aircraft on the cable")
    mode = (inputs.active_mission_mode or "").strip()
    if mode in CABLE_MISSION_MODES:
        reasons.append(f"the cable mission mode {mode} is active")
    return "; ".join(reasons) if reasons else None


def _field(mode: Any, name: str) -> Any:
    if isinstance(mode, Mapping):
        return mode.get(name)
    return getattr(mode, name, None)


def active_mission_mode(modes: Iterable[Any] | None) -> str | None:
    """The key of the mission mode that is active or runs its tree.

    A cable mode wins when several are (a parent mode and the cable mode it
    runs).
    """
    running: list[str] = []
    for mode in modes or ():
        key = str(_field(mode, "mode_key") or "").strip()
        if key and (_field(mode, "active") is True or _field(mode, "tree_running") is True):
            running.append(key)
    for key in running:
        if key in CABLE_MISSION_MODES:
            return key
    return running[0] if running else None


class RuntimeCableHold:
    """The cable hold's evidence from the Runtime API's caches."""

    def __init__(
        self,
        *,
        gripper_reading: Callable[[], tuple[int | None, float | None]],
        awareness_state: Callable[[], Any],
        mission_mode: Callable[[], str | None],
    ):
        self._gripper_reading = gripper_reading
        self._awareness_state = awareness_state
        self._mission_mode = mission_mode

    def inputs(self) -> CableHoldInputs:
        status, age = self._gripper_reading()
        awareness = self._awareness_state()
        on_cable = getattr(awareness, "on_cable", None)
        fresh = str(getattr(awareness, "freshness", "unknown")) == "fresh"
        return CableHoldInputs(
            gripper_status=status,
            gripper_status_age_s=age,
            on_cable=bool(on_cable) if fresh and on_cable is not None else None,
            active_mission_mode=self._mission_mode(),
        )

    def reason(self) -> str | None:
        """The evidence, or None. A reading that fails raises; the payload
        state reports it as not evaluable."""
        return cable_hold_reason(self.inputs())

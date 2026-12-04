"""The cable hold as the Runtime API sees it (Supervision's ``cable_hold`` rule).

A perched aircraft hangs disarmed under the power line, held only by the
magnetic gripper, and PX4 reports it disarmed and landed. While it may hang
there, nothing that restarts or reboots onboard software runs: the Runtime API
refuses ``CABLE_HOLD_GATED_COMMANDS`` (runtime stop, restart, shutdown,
service start/stop/restart and the parameter cold restart, the flight
controller reboot and the PX4 parameter baseline apply, which reboots it), a
system daemon restart (``POST /runtime/daemon/restart``) and constant
parameter writes, for every profile (sim and hil too) and never overridably.

The rule is ``iii_drone_supervision.cable_hold``; the evidence comes from the
Runtime API's own caches:

- the board's gripper status and its age (``PayloadStatusCache``);
- Core's combined drone awareness: on the cable, fresh
  (``DroneAwarenessCache``);
- the mission mode that is active or runs its tree, fresh
  (``MissionStatusCache.active_mode_key``).

``GET /cli/cable-hold`` reports ``describe()`` (``iii deploy dev``, ``iii
deploy missions`` and ``iii host provision`` read it), and so does
``latest["cable_hold"]`` of ``GET /cli/vehicle/status``.
"""

from __future__ import annotations

from typing import Any, Callable

from iii_drone_supervision.cable_hold import (
    CABLE_HOLD_CODE,
    NEVER_OVERRIDDEN,
    RESOLVE,
    CableHoldInputs,
    cable_hold_reason,
    describe,
)

from .safety import CABLE_HOLD_GATED_COMMANDS

__all__ = [
    "CABLE_HOLD_CODE",
    "CABLE_HOLD_GATED_COMMANDS",
    "RESOLVE",
    "RuntimeCableHold",
]


class RuntimeCableHold:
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
        """Why nothing may restart now, or None. A reading that fails holds:
        the evidence cannot show the aircraft off the cable."""
        try:
            return cable_hold_reason(self.inputs())
        except Exception as exc:
            return f"Cable hold: the Runtime API could not read the cable hold ({exc}): {NEVER_OVERRIDDEN}"

    def describe(self) -> dict[str, Any]:
        """``{"code", "held", "reason", "resolve", "gripper_known_open",
        "gripper_closed", "max_gripper_status_age_s", "inputs", "available",
        "source"}``."""
        try:
            described = describe(self.inputs())
        except Exception as exc:
            reason = self.reason()
            return {
                "code": CABLE_HOLD_CODE,
                "held": True,
                "reason": reason,
                "resolve": RESOLVE,
                "gripper_known_open": False,
                "gripper_closed": False,
                "inputs": {},
                "available": False,
                "error": str(exc),
                "source": "runtime_api",
            }
        return {**described, "available": True, "error": None, "source": "runtime_api"}

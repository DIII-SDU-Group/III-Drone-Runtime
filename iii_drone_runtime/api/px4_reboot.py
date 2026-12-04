"""The flight controller reboot for the operator (``iii px4 reboot``).

The system daemon owns the PX4 link and reboots the flight controller through
it (``px4_reboot`` daemon command, Supervision's
``flight_data.px4_reboot``): it refuses unless PX4 itself reports disarmed
and landed, no mission or custom operation is active, no PX4 log downloads,
no lifecycle command runs and III's flight stack is stopped. The Runtime API
adds what only it knows, read right before forwarding:

- its fused vehicle state (MAVSDK and ROS/uXRCE) must show the aircraft
  disarmed and landed, as for every runtime mutation. ``force`` overrides a
  state that cannot be read (unknown, stale, sources disagreeing), never
  "vehicle is armed" or "vehicle is in flight";
- no ``iii px4 param-baseline`` write runs (its own lock);
- the aircraft may not hang on the cable (``api.cable_hold``: the gripper
  reports CLOSED, Core reports it on the cable or a cable mission mode runs).
  Never overridden by ``force``, for every profile; a parameter baseline
  apply (which reboots) is refused the same way.

``state()`` reports every refusal without rebooting (``GET /cli/px4/reboot``,
``iii px4 reboot --dry-run`` and the CLI's look before ``--restart-iii``
stops III), ``request(force)`` reboots (``POST /cli/px4/reboot``) and
``status()`` follows it (``GET /cli/px4/reboot/status``). A parameter
baseline apply reboots through the same path (``reboot_and_wait``).

Each refusal is ``{"code", "reason", "resolve", "overridable"}``.
"""

from __future__ import annotations

from collections.abc import Callable
import time
from typing import Any

COMMAND_ID = "px4.reboot"
CABLE_HOLD = "III_CABLE_HOLD"
VEHICLE_ARMED = "VEHICLE_ARMED"
VEHICLE_NOT_LANDED = "VEHICLE_NOT_LANDED"
VEHICLE_STATE_UNKNOWN = "VEHICLE_STATE_UNKNOWN"
BASELINE_APPLYING = "PX4_PARAMETER_BASELINE_APPLYING"
DAEMON_UNAVAILABLE = "SYSTEM_DAEMON_UNAVAILABLE"
REBOOT_RUNNING = "PX4_REBOOT_RUNNING"
FINISHED_STATES = ("done", "failed")
WAIT_TIMEOUT_SECONDS = 180.0

_NEVER_OVERRIDDEN = {"vehicle is armed": VEHICLE_ARMED, "vehicle is in flight": VEHICLE_NOT_LANDED}


def refusal(code: str, reason: str, resolve: str | None = None, *, overridable: bool = False) -> dict[str, Any]:
    return {"code": code, "reason": reason, "resolve": resolve, "overridable": overridable}


def vehicle_refusal(reason: str | None) -> dict[str, Any] | None:
    """The Runtime API's vehicle gate reason as a refusal."""
    if reason is None:
        return None
    code = _NEVER_OVERRIDDEN.get(reason)
    if code is not None:
        return refusal(code, f"the Runtime API reports: {reason}",
                       "land and disarm first; --force never overrides an armed or flying aircraft")
    return refusal(VEHICLE_STATE_UNKNOWN, f"the Runtime API cannot show the aircraft disarmed and landed: {reason}",
                   "check the PX4 link ('iii px4 inspect'), or pass --force when you know the aircraft is "
                   "disarmed on the ground", overridable=True)


def blocking(refusals: list[dict[str, Any]], *, force: bool) -> list[dict[str, Any]]:
    return [item for item in refusals if not (force and item.get("overridable"))]


def describe(refusals: list[dict[str, Any]]) -> str:
    return "; ".join(str(item.get("reason")) for item in refusals)


class Px4Reboot:
    def __init__(
        self,
        *,
        daemon: Any,
        vehicle_reason: Callable[[], str | None],
        baseline_applying: Callable[[], bool] = lambda: False,
        sleep: Callable[[float], None] = time.sleep,
        clock: Callable[[], float] = time.monotonic,
        cable_hold: Callable[[], str | None] | None = None,
        cable_hold_resolve: str | None = None,
    ):
        self._daemon = daemon
        self._vehicle_reason = vehicle_reason
        self._baseline_applying = baseline_applying
        # Why the aircraft may hang on the cable now (api.cable_hold), or None.
        self._cable_hold = cable_hold
        self._cable_hold_resolve = cable_hold_resolve
        self._sleep = sleep
        self._clock = clock

    # -- the parts -----------------------------------------------------------------

    def _runtime_refusals(self, *, for_baseline: bool = False) -> list[dict[str, Any]]:
        found: list[dict[str, Any]] = []
        if self._cable_hold is not None:
            try:
                hold = self._cable_hold()
            except Exception as exc:  # a hold that cannot be read holds
                hold = f"Cable hold: the Runtime API could not read the cable hold ({exc})"
            if hold:
                found.append(refusal(CABLE_HOLD, hold, self._cable_hold_resolve))
        try:
            reason = self._vehicle_reason()
        except Exception as exc:
            reason = f"vehicle state unknown: {exc}"
        item = vehicle_refusal(reason)
        if item is not None:
            found.append(item)
        if not for_baseline and self._baseline_applying():
            found.append(refusal(BASELINE_APPLYING, "'iii px4 param-baseline' is writing PX4 parameters",
                                 "wait for it to finish; it reboots the flight controller itself"))
        return found

    def _daemon_call(self, *, force: bool, check: bool) -> dict[str, Any]:
        """The daemon's reply as ``{"ok", "allowed", "refusals", "px4_reboot", ...}``."""
        method = getattr(self._daemon, "px4_reboot", None)
        if not callable(method):
            return {"ok": False, "refusals": [refusal(DAEMON_UNAVAILABLE,
                                                      "the system daemon client cannot reboot the flight controller")]}
        try:
            reply = method(force=force, check=check)
        except Exception as exc:
            return {"ok": False, "refusals": [refusal(
                DAEMON_UNAVAILABLE, f"the system daemon did not take the reboot request: {exc}",
                "check the system daemon ('iii system daemon status'); an older daemon needs 'iii deploy dev'")]}
        if not isinstance(reply, dict):
            return {"ok": False, "refusals": [refusal(DAEMON_UNAVAILABLE, "the system daemon's reply is not an object")]}
        if reply.get("ok"):
            result = reply.get("result") if isinstance(reply.get("result"), dict) else {}
            return {"ok": True, **result}
        refusals = reply.get("refusals")
        if not isinstance(refusals, list) or not refusals:
            refusals = [refusal(str(reply.get("code") or DAEMON_UNAVAILABLE), str(reply.get("error") or "refused"))]
        return {**reply, "ok": False, "refusals": refusals}

    # -- the API -------------------------------------------------------------------

    def state(self, *, force: bool = False) -> dict[str, Any]:
        """Every refusal now; nothing is sent to PX4."""
        runtime = self._runtime_refusals()
        daemon = self._daemon_call(force=force, check=True)
        refusals = runtime + list(daemon.get("refusals") or [])
        remaining = blocking(refusals, force=force)
        return {
            "allowed": not remaining,
            "refusals": refusals,
            "blocking": [item.get("code") for item in remaining],
            "iii_running": list(daemon.get("iii_running") or []),
            "px4_reboot": daemon.get("px4_reboot") or self.status(),
        }

    def request(self, *, force: bool = False, for_baseline: bool = False) -> dict[str, Any]:
        """Reboot now unless refused; the daemon follows it (``status()``)."""
        runtime = self._runtime_refusals(for_baseline=for_baseline)
        if blocking(runtime, force=force):
            daemon = self._daemon_call(force=force, check=True)
            refusals = runtime + list(daemon.get("refusals") or [])
            remaining = blocking(refusals, force=force)
            return {
                "accepted": False,
                "message": describe(remaining),
                "refusals": refusals,
                "blocking": [item.get("code") for item in remaining],
                "iii_running": list(daemon.get("iii_running") or []),
                "px4_reboot": daemon.get("px4_reboot") or self.status(),
            }
        daemon = self._daemon_call(force=force, check=False)
        refusals = runtime + list(daemon.get("refusals") or [])
        remaining = blocking(refusals, force=force)
        accepted = bool(daemon.get("ok"))
        return {
            "accepted": accepted,
            "message": None if accepted else describe(remaining) or str(daemon.get("error") or "refused"),
            "refusals": refusals,
            "blocking": [] if accepted else [item.get("code") for item in remaining],
            "iii_running": list(daemon.get("iii_running") or []),
            "px4_reboot": daemon.get("px4_reboot") or self.status(),
        }

    def status(self) -> dict[str, Any]:
        method = getattr(self._daemon, "px4_reboot_status", None)
        if not callable(method):
            return {"active": False, "state": "unavailable", "error": "the system daemon client cannot follow a reboot"}
        try:
            status = method()
        except Exception as exc:
            return {"active": False, "state": "unavailable", "error": f"the system daemon did not answer: {exc}"}
        return status if isinstance(status, dict) else {"active": False, "state": "unavailable"}

    def active_reason(self) -> str | None:
        """Why a parameter baseline apply must wait: a reboot runs."""
        status = self.status()
        if status.get("active"):
            return f"the flight controller is rebooting ({status.get('detail') or status.get('state')})"
        return None

    def reboot_and_wait(self, *, timeout_s: float = WAIT_TIMEOUT_SECONDS) -> dict[str, Any]:
        """For a parameter baseline apply: reboot and wait until PX4 is back.

        ``{"rebooted": True, "status": ...}``, or ``{"rebooted": False,
        "reason": ...}`` when refused (for example while III runs) or when
        PX4 did not come back.
        """
        reply = self.request(for_baseline=True)
        if not reply["accepted"]:
            return {"rebooted": False, "refused": True, "reason": reply["message"], "refusals": reply["refusals"]}
        reboot_id = (reply.get("px4_reboot") or {}).get("id")
        deadline = self._clock() + timeout_s
        status: dict[str, Any] = reply.get("px4_reboot") or {}
        while self._clock() < deadline:
            status = self.status()
            if status.get("state") in FINISHED_STATES and (reboot_id is None or status.get("id") == reboot_id):
                break
            self._sleep(0.5)
        else:
            return {"rebooted": False, "refused": False, "status": status,
                    "reason": f"the flight controller did not finish its reboot within {timeout_s:.0f} s"}
        if status.get("state") != "done":
            return {"rebooted": False, "refused": False, "status": status,
                    "reason": str(status.get("error") or "the flight controller reboot failed")}
        return {"rebooted": True, "status": status}

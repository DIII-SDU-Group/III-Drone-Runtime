"""The flight controller's parameters against the profile's PX4 baseline.

On real and opti_track the PX4 that flies is the physical flight controller.
Its transport (and, for opti_track, its estimator and failsafes) must match
the profile's baseline in ``deployment/px4/parameters``; otherwise the stack starts
against a flight controller configured for something else. The baseline is
read and written through the Runtime API's own MAVLink connection, which owns
the Pi's MAVLink port.

The selected mission's owned mode replaces PX4's internal Mission mode (the
RC mode switch's Mission position). If that external mode ever stops
answering, PX4 falls back to its internal Mission mode, which would fly any
mission plan PX4 holds (one uploaded from QGroundControl). So the flight
controller must also hold no mission plan; then the fallback is refused and
PX4 stays in its current mode.
"""

from __future__ import annotations

from collections.abc import Callable
import os
from pathlib import Path
import threading
import time
from typing import Any

from iii_drone_contracts.px4_parameters import (
    APPLY_COMMAND,
    BASELINE_DIRECTORY,
    CHECKED_PROFILES,
    BaselineError,
    Px4ParameterReading,
    Px4ParameterValue,
    describe,
    load_baseline,
    mismatches,
)

# A rehearsal flies an aircraft profile against a simulated PX4, whose
# transport parameters legitimately differ from the flight controller's.
SIMULATED_PX4_ENV = "III_PX4_SIMULATED"
BASELINE_DIRECTORY_ENV = "III_PX4_BASELINE_DIR"
_AUTOSAVE_SETTLE_SECONDS = 3.0
_REBOOT_DROP_TIMEOUT_SECONDS = 30.0
_REBOOT_RETURN_TIMEOUT_SECONDS = 90.0


def default_baseline_directory() -> Path:
    configured = os.environ.get(BASELINE_DIRECTORY_ENV)
    return Path(configured) if configured else Path.cwd() / BASELINE_DIRECTORY


def _stack_domain() -> int | None:
    try:
        return int(os.environ["ROS_DOMAIN_ID"])
    except (KeyError, ValueError):  # silent: not a valid value; the fallback stands in
        return None


class Px4ParameterBaseline:
    def __init__(
        self,
        *,
        profile: str,
        adapter: Any,
        directory: Path | None = None,
        ros_domain_id: int | None = None,
        simulated_px4: bool | None = None,
        sleep: Callable[[float], None] = time.sleep,
        clock: Callable[[], float] = time.monotonic,
        rebooter: Callable[[], dict[str, Any]] | None = None,
    ):
        self.profile = profile
        # Reboots through the system daemon's PX4 link with the flight
        # controller reboot's refusals (``px4_reboot.Px4Reboot.reboot_and_wait``);
        # without it the adapter reboots directly.
        self.rebooter = rebooter
        self.adapter = adapter
        self.directory = directory or default_baseline_directory()
        self.ros_domain_id = _stack_domain() if ros_domain_id is None else ros_domain_id
        self.simulated_px4 = (
            os.environ.get(SIMULATED_PX4_ENV, "") == "1"
            if simulated_px4 is None
            else simulated_px4
        )
        self._sleep = sleep
        self._clock = clock
        self._apply_lock = threading.Lock()

    @property
    def apply_command(self) -> str:
        return APPLY_COMMAND.format(profile=self.profile)

    @property
    def applicable(self) -> bool:
        return self.profile in CHECKED_PROFILES and not self.simulated_px4

    def _baseline(self) -> dict[str, int | float]:
        return load_baseline(self.profile, self.directory, ros_domain_id=self.ros_domain_id)

    def _read(self, names: list[str]) -> dict[str, int | float | None]:
        return self.adapter.run_blocking(lambda adapter: adapter.read_parameters(names))

    def _stored_mission_items(self) -> int:
        return self.adapter.run_blocking(lambda adapter: adapter.stored_mission_items())

    def state(self) -> dict[str, Any]:
        """Compare the live parameters with the baseline; never raises.

        ``rejection`` says why the system must not boot or start against this
        flight controller, or is None.
        """

        state: dict[str, Any] = {
            "profile": self.profile,
            "applicable": self.applicable,
            "checked": False,
            "matches": None,
            "mismatches": [],
            "detail": None,
            "rejection": None,
            "apply_command": self.apply_command,
            "ros_domain_id": self.ros_domain_id,
        }
        if not self.applicable:
            state["detail"] = (
                "the PX4 is simulated"
                if self.simulated_px4
                else f"profile {self.profile} does not fly the physical flight controller"
            )
            return state
        try:
            baseline = self._baseline()
            state["parameters"] = len(baseline)
            actual = self._read(list(baseline))
        except BaselineError as exc:
            state["detail"] = str(exc)
        except Exception as exc:
            state["detail"] = f"the PX4 MAVLink link is not usable: {exc}"
        else:
            differences = mismatches(baseline, actual)
            state.update(
                checked=True,
                matches=not differences,
                mismatches=differences,
                detail=describe(differences) if differences else None,
            )
        problems: list[str] = []
        if not state["matches"]:
            problem = (
                f"PX4 parameters differ from the {self.profile} baseline: {state['detail']}"
                if state["checked"]
                else f"PX4 parameters could not be checked against the {self.profile} "
                f"baseline: {state['detail']}"
            )
            problems.append(f"{problem}. Run `{self.apply_command}`.")
        try:
            items = self._stored_mission_items()
        except Exception as exc:
            state["stored_mission_items"] = None
            problems.append(
                f"PX4's stored mission plan could not be read: {exc}. Without that, "
                "the RC switch's Mission position is not known to be safe."
            )
        else:
            state["stored_mission_items"] = items
            if items:
                problems.append(
                    f"PX4 holds a mission plan with {items} items. The RC switch's Mission "
                    "position starts the selected III mission, but would fly this plan if the "
                    "stack stopped answering. Remove it in QGroundControl (Plan view, "
                    "remove all items, upload)."
                )
        if problems:
            state["rejection"] = " ".join(problems)
        return state

    def rejection_reason(self) -> str | None:
        return self.state()["rejection"]

    def read(self, names: list[str] | None = None) -> dict[str, Any]:
        """The flight controller's parameter values; nothing is written. Never raises.

        With ``names`` those parameters, otherwise every parameter PX4 lists.
        ``iii px4 param-baseline --adopt`` takes them into the baseline files
        of the ground computer's workspace.
        """

        reading = Px4ParameterReading(
            profile=self.profile, applicable=self.applicable, read=False, complete=names is None
        )
        try:
            values = (
                self.adapter.run_blocking(lambda adapter: adapter.read_all_parameters())
                if names is None
                else self._read(list(names))
            )
        except Exception as exc:
            reading.detail = f"the PX4 MAVLink link is not usable: {exc}"
            return reading.model_dump()
        reading.read = True
        reading.parameters = [
            Px4ParameterValue.of(name, value) for name, value in values.items() if value is not None
        ]
        reading.missing = [name for name, value in values.items() if value is None]
        return reading.model_dump()

    def applying(self) -> bool:
        """A baseline is being written (a flight controller reboot waits)."""
        return self._apply_lock.locked()

    def apply(self) -> dict[str, Any]:
        """Write the differing parameters, reboot the flight controller, verify.

        The caller has already established that the aircraft is disarmed and
        landed.
        """

        if not self.applicable:
            raise RuntimeError(self.state()["detail"])
        if not self._apply_lock.acquire(blocking=False):
            raise RuntimeError("a PX4 parameter baseline is already being applied")
        try:
            baseline = self._baseline()
            before = self._read(list(baseline))
            differences = mismatches(baseline, before)
            if not differences:
                return {"profile": self.profile, "changed": [], "rebooted": False, "matches": True}
            for item in differences:
                name = str(item["name"])
                expected = baseline[name]
                # Write with the type PX4 reported; an unreadable parameter
                # takes the type of the baseline's literal.
                current = before.get(name)
                value = float(expected) if isinstance(current, float) else expected
                self.adapter.run_blocking(
                    lambda adapter, name=name, value=value: adapter.write_parameter(name, value)
                )
            written = mismatches(baseline, self._read(list(baseline)))
            if written:
                raise RuntimeError(
                    f"PX4 did not accept the baseline: {describe(written)}"
                )
            # PX4 saves changed parameters on its own shortly after a write.
            self._sleep(_AUTOSAVE_SETTLE_SECONDS)
            if self.rebooter is not None:
                outcome = self.rebooter()
                if not outcome.get("rebooted"):
                    if not outcome.get("refused"):
                        raise RuntimeError(
                            "the parameters were written, but the flight controller reboot "
                            f"failed: {outcome.get('reason')}"
                        )
                    # Written and read back; the reboot is left to `iii px4 reboot`.
                    return {
                        "profile": self.profile,
                        "changed": differences,
                        "rebooted": False,
                        "matches": True,
                        "reboot_needed": True,
                        "reboot_refused": outcome.get("reason"),
                        "reboot_refusals": outcome.get("refusals") or [],
                    }
            else:
                self.adapter.run_blocking(lambda adapter: adapter.reboot_flight_controller())
                self._wait_connected(False, _REBOOT_DROP_TIMEOUT_SECONDS, "did not reboot")
                self._wait_connected(
                    True, _REBOOT_RETURN_TIMEOUT_SECONDS, "did not come back after its reboot"
                )
            after = self._verify_after_reboot(baseline)
            if after:
                raise RuntimeError(
                    f"PX4 lost the baseline over its reboot: {describe(after)}"
                )
            return {
                "profile": self.profile,
                "changed": differences,
                "rebooted": True,
                "matches": True,
            }
        finally:
            self._apply_lock.release()

    def _wait_connected(self, connected: bool, timeout: float, failure: str) -> None:
        deadline = self._clock() + timeout
        while self._clock() < deadline:
            if bool(self.adapter.status().connected) is connected:
                return
            self._sleep(0.5)
        raise RuntimeError(f"the flight controller {failure} within {timeout:.0f} s")

    def _verify_after_reboot(self, baseline: dict[str, int | float]) -> list[dict[str, Any]]:
        # The parameter server answers a little after the first heartbeat.
        deadline = self._clock() + 20.0
        differences: list[dict[str, Any]] = []
        while True:
            try:
                differences = mismatches(baseline, self._read(list(baseline)))
            except Exception:
                differences = [{"name": name, "expected": value, "actual": None}
                               for name, value in baseline.items()]
            if not differences or self._clock() >= deadline:
                return differences
            self._sleep(1.0)

"""Whether III runs, and stopping it automatically after the aircraft disarms.

Only the III system depends on the Pi's Ethernet link to PX4 (the runtime
API's own MAVSDK link does not count as III). On the aircraft profiles III is
therefore stopped once a flight is over, which frees the link for staging
PX4's logs (see ``px4_log_stager``):

- when the aircraft disarms and no mission or custom operation is active;
- when a mission or custom operation that was active at the disarm ends while
  the aircraft stays disarmed.

The stop waits ``GRACE_SECONDS`` and re-checks (still disarmed, nothing
active, III still running) first, so the flight recorder can close the
flight's last recording as landed (it debounces landing for 2 s). Nothing is
stopped while armed, while III is not running or is starting or stopping,
while the mission or custom operation state cannot be read, or on states seen
at startup: only transitions this process observed count.

The stop goes through the operator's own ``runtime.stop`` path (the same
handler, mutation gate and events as ``iii system stop`` and the GUI) with a
stop reason. Enabled by default on the ``real`` and ``opti_track`` profiles
only: SIM and HIL soak tooling flies many flights in one III session.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import threading
import time
from typing import Any, Callable, Literal, Mapping

IiiRunState = Literal["running", "stopped", "transition", "unknown"]

GRACE_SECONDS = 5.0
# A cached III state older than this is unknown (the observer stalled).
STATE_STALE_SECONDS = 5.0
AUTO_STOP_PROFILES = frozenset({"real", "opti_track"})

REASON_DISARMED = "auto stop: disarmed"
REASON_MISSION_ENDED = "auto stop: mission ended while disarmed"
REASON_OPERATION_ENDED = "auto stop: custom operation ended while disarmed"
AUTO_STOP_CLIENT_LABEL = "runtime auto stop"


def auto_stop_default(profile: str | None) -> bool:
    return (profile or "").strip().lower() in AUTO_STOP_PROFILES


def classify_iii(
    daemon_status: Mapping[str, Any] | None, *, daemon_unit_active: bool | None
) -> IiiRunState:
    """III's state from the daemon's ``runtime_status`` snapshot.

    running: every managed node active and every service ready. stopped: not
    booted, or no node meant to be active and no service process alive (what
    ``iii system stop`` leaves). transition: anything between (starting,
    stopping, recovering a node). unknown: the daemon cannot be read while its
    unit runs.
    """
    if daemon_status is None:
        return "stopped" if daemon_unit_active is False else "unknown"
    if not daemon_status.get("booted"):
        return "stopped"
    if daemon_status.get("active") is True:
        return "running"
    processes = daemon_status.get("processes")
    if isinstance(processes, Mapping):
        wanted = any(
            isinstance(process, Mapping) and process.get("desired_active")
            for process in processes.values()
        )
    else:
        nodes = daemon_status.get("managed_nodes") or {}
        wanted = isinstance(nodes, Mapping) and any(
            label != "inactive" for label in nodes.values()
        )
    services = daemon_status.get("services") or {}
    serving = isinstance(services, Mapping) and any(
        isinstance(service, Mapping) and service.get("alive")
        for service in services.values()
    )
    return "transition" if wanted or serving else "stopped"


def iii_state_of(status: Any) -> IiiRunState:
    """The III state of a ``RuntimeSystemStatus`` (or a test double)."""
    value = getattr(status, "iii_state", None)
    if value in ("running", "stopped", "transition"):
        return value
    booted = getattr(status, "runtime_booted", None)
    if booted is False:
        return "stopped"
    if booted is True and getattr(status, "system_active", None) is True:
        return "running"
    return "unknown"


class IiiLifecycle:
    """The last observed III state, shared by the auto stop and the log stager.

    While a runtime lifecycle command (start, stop, boot, ...) runs through
    this API, III is in transition whatever the daemon last said, and once it
    finished the state is unknown until the next observation.
    """

    def __init__(
        self,
        *,
        stale_seconds: float = STATE_STALE_SECONDS,
        monotonic: Callable[[], float] = time.monotonic,
    ):
        self._stale = stale_seconds
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._state: IiiRunState = "unknown"
        self._observed_at: float | None = None
        self._status: Any = None
        self._commands = 0

    def observe(self, status: Any) -> IiiRunState:
        state = iii_state_of(status)
        with self._lock:
            self._status = status
            self._state = state
            self._observed_at = self._monotonic()
        return self.state()

    def state(self) -> IiiRunState:
        with self._lock:
            if self._commands:
                return "transition"
            if self._observed_at is None or self._monotonic() - self._observed_at > self._stale:
                return "unknown"
            return self._state

    def status(self) -> Any:
        """The last ``RuntimeSystemStatus`` observed (None before the first)."""
        with self._lock:
            return self._status

    def command_started(self) -> None:
        with self._lock:
            self._commands += 1

    def command_finished(self) -> None:
        with self._lock:
            self._commands = max(0, self._commands - 1)
            # What the daemon said before the command no longer holds.
            self._observed_at = None


@dataclass(frozen=True)
class LifecycleObservation:
    """One look at the aircraft; None means it could not be read."""

    armed: bool | None
    mission_active: bool | None
    operation_active: bool | None
    iii: IiiRunState


@dataclass(frozen=True)
class AutoStopSnapshot:
    enabled: bool
    # disabled | idle | pending (grace period running) | stopping
    state: Literal["disabled", "idle", "pending", "stopping"]
    detail: str
    pending_reason: str | None = None
    # ISO 8601 UTC: when the pending stop is due.
    stop_due_at: str | None = None
    last_reason: str | None = None
    # stopped | failed | cancelled
    last_result: str | None = None
    last_detail: str | None = None
    last_at: str | None = None

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class _Pending:
    reason: str
    due: float
    due_at: str


def _spawn_thread(work: Callable[[], None]) -> None:
    threading.Thread(target=work, name="iii-auto-stop", daemon=True).start()


class AutoStopMonitor:
    """Stops III after a flight; fed one ``LifecycleObservation`` per tick."""

    def __init__(
        self,
        *,
        enabled: bool,
        stop: Callable[[str], tuple[bool, str]],
        event: Callable[[str, str, dict[str, Any]], None] | None = None,
        grace_seconds: float = GRACE_SECONDS,
        monotonic: Callable[[], float] = time.monotonic,
        wall_clock: Callable[[], float] = time.time,
        spawn: Callable[[Callable[[], None]], None] = _spawn_thread,
    ):
        self.enabled = enabled
        self._stop = stop
        self._event = event
        self._grace = grace_seconds
        self._monotonic = monotonic
        self._wall = wall_clock
        self._spawn = spawn
        self._lock = threading.Lock()
        self._armed: bool | None = None
        # Set by an observed arm -> disarm; consumed by a stop or a skip.
        self._flight_ended = False
        # The work ("mission", "custom operation") active since that disarm.
        self._work_since_disarm: str | None = None
        self._pending: _Pending | None = None
        self._stopping = False
        self._detail = (
            "stops III after a flight once disarmed with no mission running"
            if enabled
            else "disabled for this runtime profile"
        )
        self._last: tuple[str, str, str, str] | None = None  # reason, result, detail, at
        self._outbox: list[tuple[str, str, dict[str, Any]]] = []

    # -- state ---------------------------------------------------------------

    def state(self) -> AutoStopSnapshot:
        with self._lock:
            pending = self._pending
            last = self._last
            if not self.enabled:
                phase = "disabled"
            elif self._stopping:
                phase = "stopping"
            elif pending is not None:
                phase = "pending"
            else:
                phase = "idle"
            return AutoStopSnapshot(
                enabled=self.enabled,
                state=phase,
                detail=self._detail,
                pending_reason=pending.reason if pending else None,
                stop_due_at=pending.due_at if pending else None,
                last_reason=last[0] if last else None,
                last_result=last[1] if last else None,
                last_detail=last[2] if last else None,
                last_at=last[3] if last else None,
            )

    # -- observing -----------------------------------------------------------

    def observe(self, observation: LifecycleObservation) -> None:
        with self._lock:
            run = self._observe(observation)
            outbox, self._outbox = self._outbox, []
        # Events go out without the lock: their sink reads this state.
        for message, severity, details in outbox:
            self._emit(message, severity, details)
        if run is not None:
            self._spawn(run)

    def _observe(self, seen: LifecycleObservation) -> Callable[[], None] | None:
        armed = seen.armed
        if armed is True:
            if self._pending is not None:
                self._cancel("the aircraft armed again")
            self._flight_ended = False
            self._work_since_disarm = None
        elif armed is False and self._armed is True:
            self._flight_ended = True
            self._work_since_disarm = None
            if self.enabled and not self._stopping:
                self._detail = "disarmed: checking for an active mission"
        if armed is not None:
            self._armed = armed
        if not self.enabled or self._stopping or not self._flight_ended:
            return None

        work = _active_work(seen)
        if seen.iii in ("stopped", "transition"):
            # Nothing to stop, or someone else is starting or stopping it.
            if self._pending is not None:
                self._cancel(f"III is {_iii_words(seen.iii)}")
            self._flight_ended = False
            self._detail = f"disarmed while III was {_iii_words(seen.iii)}; nothing to stop"
            return None
        if work is True:
            name = _work_name(seen)
            self._work_since_disarm = name
            if self._pending is not None:
                self._cancel(f"a {name} started")
            self._detail = f"disarmed with a {name} active; III stops when it ends"
            return None
        if work is None or seen.iii == "unknown" or armed is not False:
            if self._pending is not None:
                self._cancel(_unreadable(seen))
            self._detail = f"disarmed, but {_unreadable(seen)}: not stopping III"
            return None

        now = self._monotonic()
        if self._pending is None:
            reason = {
                None: REASON_DISARMED,
                "mission": REASON_MISSION_ENDED,
                "custom operation": REASON_OPERATION_ENDED,
            }[self._work_since_disarm]
            due_at = datetime.fromtimestamp(self._wall() + self._grace, timezone.utc)
            self._pending = _Pending(reason, now + self._grace, _iso(due_at))
            self._detail = f"III stops in {self._grace:.0f} s ({reason})"
            self._outbox.append(
                (
                    f"III stops automatically in {self._grace:.0f} s unless the aircraft arms "
                    f"or a mission starts ({reason})",
                    "info",
                    {"reason": reason, "result": "pending"},
                )
            )
            return None
        if now < self._pending.due:
            return None
        reason = self._pending.reason
        self._pending = None
        self._flight_ended = False
        self._work_since_disarm = None
        self._stopping = True
        self._detail = f"stopping III ({reason})"
        return lambda: self._run_stop(reason)

    def _cancel(self, why: str) -> None:
        pending = self._pending
        self._pending = None
        if pending is not None:
            self._record(pending.reason, "cancelled", f"automatic stop cancelled: {why}")

    def _run_stop(self, reason: str) -> None:
        try:
            ok, detail = self._stop(reason)
        except Exception as exc:  # the stop path reports, never raises here
            ok, detail = False, str(exc)
        with self._lock:
            self._stopping = False
            if ok:
                message = f"III stopped automatically after disarm ({reason})"
                self._detail = message
                self._record(reason, "stopped", message)
            else:
                message = f"automatic III stop failed ({reason}): {detail}"
                self._detail = message
                self._record(reason, "failed", message)
        self._emit(message, "info" if ok else "warning", {"reason": reason, "result": "stopped" if ok else "failed"})

    def _record(self, reason: str, result: str, detail: str) -> None:
        self._last = (reason, result, detail, _iso(datetime.fromtimestamp(self._wall(), timezone.utc)))
        if result == "cancelled":
            self._outbox.append((detail, "info", {"reason": reason, "result": result}))

    def _emit(self, message: str, severity: str, details: dict[str, Any]) -> None:
        if self._event is None:
            return
        try:
            self._event(message, severity, details)
        except Exception:
            pass


def _active_work(seen: LifecycleObservation) -> bool | None:
    """True if a mission or custom operation is active; None if unreadable."""
    if seen.mission_active is True or seen.operation_active is True:
        return True
    if seen.mission_active is None or seen.operation_active is None:
        return None
    return False


def _work_name(seen: LifecycleObservation) -> str:
    return "mission" if seen.mission_active is True else "custom operation"


def _unreadable(seen: LifecycleObservation) -> str:
    if seen.armed is None:
        return "the arm state cannot be read"
    if seen.mission_active is None:
        return "the mission state cannot be read"
    if seen.operation_active is None:
        return "the custom operation state cannot be read"
    return "III's state cannot be read"


def _iii_words(state: IiiRunState) -> str:
    return {
        "stopped": "not running",
        "transition": "starting or stopping",
        "running": "running",
        "unknown": "in an unknown state",
    }[state]


def _iso(value: datetime) -> str:
    return value.isoformat().replace("+00:00", "Z")

"""Whether III runs, as the system daemon reports it.

The system state's ``iii_state`` (running, stopped, transition, unknown) is
read once a second from the daemon's ``runtime_status``. While a runtime
lifecycle command (start, stop, boot, ...) runs through this API, III is in
transition whatever the daemon last said.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable, Literal, Mapping

IiiRunState = Literal["running", "stopped", "transition", "unknown"]

# A cached III state older than this is unknown (the observer stalled).
STATE_STALE_SECONDS = 5.0


def classify_iii(
    daemon_status: Mapping[str, Any] | None, *, daemon_unit_active: bool | None
) -> IiiRunState:
    """III's state from the daemon's ``runtime_status`` snapshot.

    running: every managed node active and every service ready. stopped: not
    booted, or no node meant to be active and no service process alive (what
    ``iii system stop`` and the daemon's auto stop leave). transition:
    anything between (starting, stopping, recovering a node). unknown: the
    daemon cannot be read while its unit runs.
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
    """The last observed III state.

    While a runtime lifecycle command runs through this API, III is in
    transition, and once it finished the state is unknown until the next
    observation.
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

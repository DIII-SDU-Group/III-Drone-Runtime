"""The system daemon's lifecycle operations, followed for the GUI and the remote CLI.

The daemon reports each lifecycle operation (boot, start, stop, restart warm or
cold, shutdown, a service command, auto-boot, "Apply pending constants") step
by step (``lifecycle_progress``). This monitor follows the running or latest
one with the daemon's long poll and hands every new snapshot to
``on_change``; the API publishes it in the system domain
(``SystemDomainState.lifecycle_operation``) over the GUI's WebSocket, so the
GUI shows the steps live and, after a reload, finds the running operation in
its first snapshot. ``GET /cli/system/lifecycle`` passes the daemon's long poll
through for a remote CLI.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Any, Callable

from iii_drone_contracts import LifecycleOperation

LOGGER = logging.getLogger("iii_drone_runtime.lifecycle_progress")

WAIT_SECONDS = 10.0
# Snapshots closer together than this are coalesced (a start's node
# transitions come in bursts).
MIN_INTERVAL_SECONDS = 0.2
RETRY_SECONDS = 1.0
UNSUPPORTED_RETRY_SECONDS = 30.0
MAX_CLIENT_WAIT_SECONDS = 25.0
# A running operation whose daemon stops answering this long is shown as
# failed (the daemon stopped or restarted during it): it never stays
# "running" in the GUI.
LOST_AFTER_SECONDS = 5.0


def operation_model(operation: Any) -> LifecycleOperation | None:
    if not isinstance(operation, dict):
        return None
    try:
        return LifecycleOperation.model_validate(operation)
    except Exception as exc:  # noqa: BLE001 - a malformed snapshot is skipped, not fatal
        LOGGER.warning("ignoring a malformed lifecycle operation: %s", exc)
        return None


class LifecycleProgressMonitor:
    def __init__(
        self,
        daemon_client: Any,
        *,
        on_change: Callable[[LifecycleOperation | None], None] | None = None,
        wait_seconds: float = WAIT_SECONDS,
        min_interval_seconds: float = MIN_INTERVAL_SECONDS,
        sleep: Callable[[float], None] | None = None,
    ):
        self._client = daemon_client
        self.on_change = on_change
        self._wait_seconds = wait_seconds
        self._min_interval_seconds = min_interval_seconds
        self._stop = threading.Event()
        self._sleep = sleep or self._stop.wait
        self._lock = threading.Lock()
        self._latest: LifecycleOperation | None = None
        self._thread: threading.Thread | None = None
        self._unanswered_since: float | None = None

    @property
    def supported(self) -> bool:
        return callable(getattr(self._client, "lifecycle_progress", None))

    def latest(self) -> LifecycleOperation | None:
        with self._lock:
            return self._latest

    def start(self) -> None:
        if not self.supported or (self._thread is not None and self._thread.is_alive()):
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="lifecycle-progress", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=1.0)

    def poll_once(self, since: int = 0, wait_seconds: float | None = None) -> int:
        """One long poll for the running or latest operation; returns the new sequence number."""
        reply = self._client.lifecycle_progress(
            None, since=since, wait_sec=self._wait_seconds if wait_seconds is None else wait_seconds
        )
        self._unanswered_since = None
        raw = reply.get("operation") if isinstance(reply, dict) else None
        operation = operation_model(raw)
        if operation is not None or raw is None:
            # None: a daemon that has run no operation yet (it restarted).
            self._set(operation)
        # The daemon's own sequence number (a restarted daemon counts from 0 again).
        return int((reply or {}).get("seq") or 0) if isinstance(reply, dict) else since

    def _set(self, operation: LifecycleOperation | None) -> None:
        with self._lock:
            previous = self._latest
            changed = (previous is None) != (operation is None) or (
                operation is not None and previous is not None and operation.model_dump() != previous.model_dump()
            )
            self._latest = operation
        if changed and self.on_change is not None:
            try:
                self.on_change(operation)
            except Exception as exc:  # noqa: BLE001 - publishing never stops the follow
                LOGGER.warning("publishing the lifecycle operation failed: %s", exc)

    def daemon_unanswered(self, error: str, now: float | None = None) -> None:
        """The daemon did not answer: a running operation is lost after ``LOST_AFTER_SECONDS``."""
        now = time.monotonic() if now is None else now
        if self._unanswered_since is None:
            self._unanswered_since = now
            return
        if now - self._unanswered_since < LOST_AFTER_SECONDS:
            return
        latest = self.latest()
        if latest is not None and latest.state in ("running", "queued"):
            self._set(latest.model_copy(update={
                "state": "failed",
                "error": f"the system daemon stopped answering during this operation ({error})",
            }))

    def _run(self) -> None:
        since = 0
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                since = self.poll_once(since)
            except Exception as exc:  # noqa: BLE001 - the daemon is down or restarting
                unsupported = "Unknown command" in str(exc)
                if not unsupported:
                    self.daemon_unanswered(str(exc))
                    # A restarted daemon numbers its events from 0.
                    since = 0
                self._sleep(UNSUPPORTED_RETRY_SECONDS if unsupported else RETRY_SECONDS)
                continue
            spent = time.monotonic() - started
            if spent < self._min_interval_seconds:
                self._sleep(self._min_interval_seconds - spent)

    def read(self, operation_id: str | None = None, *, since: int = 0, wait_seconds: float = 0.0) -> dict:
        """The daemon's ``lifecycle_progress`` reply (a bounded long poll), for a remote CLI."""
        if not self.supported:
            raise RuntimeError("the system daemon client cannot follow lifecycle operations")
        wait = max(0.0, min(float(wait_seconds), MAX_CLIENT_WAIT_SECONDS))
        return self._client.lifecycle_progress(operation_id or None, since=int(since), wait_sec=wait)

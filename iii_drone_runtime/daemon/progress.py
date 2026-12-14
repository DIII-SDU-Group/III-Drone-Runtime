"""Follow a lifecycle operation of the system daemon (``lifecycle_progress``).

The III CLI on the runtime host and the Runtime API (for the GUI) follow the
daemon's operations with :func:`follow_operation`; the operation and its step
states are ``iii.lifecycle-operation/v1`` (``iii_drone_contracts.lifecycle``).
"""

from __future__ import annotations

from threading import Event
import time
from typing import Any, Callable, Mapping

FINAL_STATES = ("succeeded", "failed")
UNSUPPORTED_MARK = "Unknown command"


def is_final(operation: Mapping[str, Any] | None) -> bool:
    return isinstance(operation, Mapping) and operation.get("state") in FINAL_STATES


def follow_operation(
    fetch: Callable[..., dict],
    operation_id: str | None,
    *,
    on_operation: Callable[[dict], None],
    stop: Event | None = None,
    wait_sec: float = 10.0,
    retry_sec: float = 1.0,
    sleep: Callable[[float], None] = time.sleep,
) -> dict | None:
    """Call ``on_operation`` with every new snapshot of the operation until it ends.

    ``fetch`` is ``DaemonClient.lifecycle_progress``. A named operation is
    followed to its end; ``None`` follows the running or latest one forever
    (until ``stop``). A daemon that does not answer (restarting) is asked
    again every ``retry_sec``; one that does not know the command (an older
    daemon) ends the follow. Returns the last snapshot.
    """
    since = 0
    last: dict | None = None
    while stop is None or not stop.is_set():
        try:
            reply = fetch(operation_id, since=since, wait_sec=wait_sec)
        except Exception as exc:  # noqa: BLE001 - a daemon that is restarting answers later
            if UNSUPPORTED_MARK in str(exc):
                return last
            if stop is not None:
                if stop.wait(retry_sec):
                    break
            else:
                sleep(retry_sec)
            continue
        since = int(reply.get("seq") or since)
        operation = reply.get("operation")
        if isinstance(operation, dict) and (reply.get("events") or last is None or operation != last):
            last = operation
            on_operation(operation)
        if operation_id and is_final(operation):
            return last
    return last

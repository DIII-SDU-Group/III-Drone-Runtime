"""Bounded runtime event collection."""

from __future__ import annotations

from collections import OrderedDict, deque
import logging
import threading
import time
from typing import Any, Callable, Deque, Mapping
import uuid

from iii_drone_contracts import CommandResultMessage, EventSource, OperatorEvent

LOGGER = logging.getLogger("iii_drone_runtime.events")
LOGGER.setLevel(logging.INFO)


class RuntimeEventLog:
    def __init__(
        self,
        max_events: int = 200,
        *,
        sink: Callable[[OperatorEvent], None] | None = None,
    ):
        self._events: Deque[OperatorEvent] = deque(maxlen=max_events)
        self._sink = sink
        self._transitions: dict[str, tuple[bool, str | None, OperatorEvent]] = {}
        self.persistence_error: str | None = None
        self._mutex = threading.RLock()
        # request_id -> monotonic time of the request, for the result's duration.
        self._request_started: OrderedDict[str, float] = OrderedDict()

    def append(self, event: OperatorEvent) -> OperatorEvent:
        with self._mutex:
            self._events.append(event)
            if self._sink is not None:
                try:
                    self._sink(event)
                    self.persistence_error = None
                except Exception as exc:
                    observed = str(exc)
                    if observed != self.persistence_error:
                        LOGGER.error("runtime event persistence failed: %s", exc)
                    self.persistence_error = observed
        return event

    def record_command_request(
        self,
        *,
        command_id: str,
        request_id: str,
        source: EventSource,
        client_label: str | None = None,
        mutating: bool = False,
    ) -> OperatorEvent:
        event = self.append(
            OperatorEvent(
                event_id=str(uuid.uuid4()),
                source=source,
                category="command_request",
                severity="info",
                message=f"command requested: {command_id}",
                request_id=request_id,
                command_id=command_id,
                details={"client_label": client_label, "mutating": mutating},
            )
        )
        self._note_request_start(request_id)
        if mutating:
            LOGGER.debug(
                "command requested: %s (request %s, client %s)",
                command_id,
                request_id,
                client_label or "-",
            )
        return event

    def _note_request_start(self, request_id: str) -> None:
        with self._mutex:
            self._request_started.setdefault(request_id, time.monotonic())
            self._request_started.move_to_end(request_id)
            while len(self._request_started) > 256:
                self._request_started.popitem(last=False)

    def record_command_decision(
        self,
        *,
        command_id: str,
        request_id: str,
        accepted: bool,
        reason: str | None,
        source: EventSource = EventSource.RUNTIME,
        client_label: str | None = None,
        mutating: bool = True,
        details: Mapping[str, Any] | None = None,
    ) -> OperatorEvent:
        severity = "info" if accepted else "warning"
        message = f"command {'accepted' if accepted else 'rejected'}: {command_id}"
        if reason:
            message = f"{message} - {reason}"
        # Who asked (docs/flight-data.md "Requests"): the HTTP request's
        # requester, None for the runtime's own decisions.
        requester = _requester(client_label, request_id)
        event = self.append(
            OperatorEvent(
                event_id=str(uuid.uuid4()),
                source=source,
                category="command_decision",
                severity=severity,
                message=message,
                request_id=request_id,
                command_id=command_id,
                details={
                    "client_label": client_label,
                    "accepted": accepted,
                    "reason": reason,
                    **({"requester": requester} if requester else {}),
                    **dict(details or {}),
                },
            )
        )
        self._note_request_start(request_id)
        if mutating:
            # The request id is the system daemon's operation id for a
            # lifecycle command: this line and the daemon's join on it.
            LOGGER.log(
                logging.INFO if accepted else logging.WARNING,
                "%s (request %s, client %s%s)",
                message,
                request_id,
                client_label or "-",
                f", by {_describe(requester)}" if requester else "",
                extra={"command_id": command_id, "request_id": request_id},
            )
        return event

    def record_command_result(self, result: CommandResultMessage) -> OperatorEvent:
        with self._mutex:
            started = self._request_started.pop(result.request_id, None)
        duration = "" if started is None else f", {time.monotonic() - started:.1f} s"
        if result.status == "succeeded":
            LOGGER.info(
                "command %s %s (request %s%s)",
                result.command_id,
                result.status,
                result.request_id,
                duration,
            )
        elif result.status in {"failed", "rejected", "cancelled"}:
            LOGGER.warning(
                "command %s %s (request %s%s): %s",
                result.command_id,
                result.status,
                result.request_id,
                duration,
                _result_summary(result),
            )
        return self.append(
            OperatorEvent(
                event_id=str(uuid.uuid4()),
                source=EventSource.RUNTIME,
                category="command_result",
                severity="info" if result.status == "succeeded" else "warning",
                message=f"command result: {result.command_id} {result.status}",
                request_id=result.request_id,
                command_id=result.command_id,
                details=result.model_dump(mode="json"),
            )
        )

    def record_command_progress(
        self,
        *,
        command_id: str,
        request_id: str,
        stage: str,
        status: str,
        detail: str,
        result: dict | None = None,
    ) -> OperatorEvent:
        return self.append(
            OperatorEvent(
                event_id=str(uuid.uuid4()),
                source=EventSource.RUNTIME,
                category="command_progress",
                severity="warning" if status in {"degraded", "failed"} else "info",
                message=f"{stage}: {detail}",
                request_id=request_id,
                command_id=command_id,
                details={"stage": stage, "status": status, "result": result or {}},
            )
        )

    def record_availability_change(
        self, *, label: str, available: bool, reason: str | None = None
    ) -> OperatorEvent:
        with self._mutex:
            previous = self._transitions.get(label)
            if previous is not None and previous[:2] == (available, reason):
                return previous[2]
            event = self.append(
                OperatorEvent(
                    event_id=str(uuid.uuid4()),
                    source=EventSource.RUNTIME,
                    category="availability",
                    severity="info" if available else "warning",
                    message=f"{label} {'available' if available else 'unavailable'}",
                    details={"label": label, "available": available, "reason": reason},
                )
            )
            self._transitions[label] = (available, reason, event)
            return event

    def record_runtime_validation_failure(
        self, *, message: str, request_id: str | None = None
    ) -> OperatorEvent:
        return self.append(
            OperatorEvent(
                event_id=str(uuid.uuid4()),
                source=EventSource.RUNTIME,
                category="validation_failure",
                severity="warning",
                message=message,
                request_id=request_id,
            )
        )

    def record_cli_rejection(
        self,
        *,
        command_id: str,
        request_id: str,
        client_label: str | None,
        reason: str,
    ) -> OperatorEvent:
        event = self.record_command_decision(
            command_id=command_id,
            request_id=request_id,
            accepted=False,
            reason=reason,
            source=EventSource.CLI,
            client_label=client_label,
            mutating=True,
        )
        event.category = "remote_cli_conflict"
        return event

    def recent(self) -> list[OperatorEvent]:
        with self._mutex:
            return list(self._events)


def _requester(client_label: str | None, request_id: str | None) -> dict | None:
    """The current HTTP request's requester as relayed by the Runtime API (None outside one)."""
    from . import requesters

    if requesters.current() is None:
        return None
    try:
        return requesters.relayed(client_label, request_id)
    except Exception:  # noqa: BLE001  # silent: attribution never fails a decision
        return None


def _describe(requester: Mapping[str, Any]) -> str:
    """The requester without what the line names already (the client label, the request id)."""
    from . import requesters

    own = {key: value for key, value in requester.items() if key not in ("via", "client", "request_id")}
    return requesters.describe(own)


def _result_summary(result: CommandResultMessage) -> str:
    """The reason of a failed, rejected or cancelled command, in one short line."""
    if result.rejection is not None:
        return result.rejection.message
    text = repr(result.result) if result.result else "no result"
    return text if len(text) <= 300 else text[:297] + "..."

"""Flight data from the system daemon, for the operator.

The system daemon owns flight data: flights and their cuts, the recording,
the PX4 link's telemetry, PX4's logs (listed at each cut, downloaded when
``iii flight-data pull`` asks) and the retention. The Runtime API reads the
daemon's ``flight_data`` status once a second (``{"command":
"flight_data_status"}``), publishes it as the ``flight_data`` domain with the
flights read from the tree, turns its changes into operator events, forwards
``iii flight-data pull``'s download requests (``request_px4_download``) and
reads ``px4_log.blocking`` to refuse a mission start, a PX4 parameter baseline
apply and a flight controller reboot while a PX4 log downloads (III's arming
authority has PX4 deny arming meanwhile).

A flight controller reboot (``iii px4 reboot``, the daemon's ``px4_reboot``)
drops the PX4 link on purpose. While it runs and is not overdue
(``PX4_REBOOT_TIMEOUT_SECONDS``), the link's loss and return are reported as
its stages (info), not as a lost link (warning); a reboot that fails, runs
past the timeout or ends without the link warns.
"""

from __future__ import annotations

import logging
import threading
from time import monotonic
from typing import Any, Callable

from iii_drone_contracts import (
    ActionStartResponse,
    CommandId,
    CommandRejection,
    CommandRequest,
    ErrorCode,
    EventSource,
    FlightDataDomainState,
    FlightDataPx4Reboot,
    FlightDataStatus,
    FlightTimeline,
    HandlerPermission,
)
from iii_drone_contracts.envelopes import Freshness, SourceAvailability

from .dispatch import DispatchRegistry
from .events import RuntimeEventLog
from .flight_data import FlightTree

LOGGER = logging.getLogger("iii_drone_runtime.flight_data")

# The daemon's refusal code while the newest PX4 log downloads.
PX4_LOG_DOWNLOAD_IN_PROGRESS = "PX4_LOG_DOWNLOAD_IN_PROGRESS"
# A status read older than this is stale; a gate reads the daemon again.
STATUS_STALE_SECONDS = 3.0
GATE_MAX_AGE_SECONDS = 1.5
# A reboot still running after this is overdue: PX4's link loss is a fault
# again. The daemon gives up by itself well before (about 160 s at most);
# the same as ``iii px4 reboot --timeout``'s default.
PX4_REBOOT_TIMEOUT_SECONDS = 180.0
PX4_REBOOT_FINISHED_STATES = ("done", "failed")

EventSink = Callable[[str, str, str, dict[str, Any]], None]


def format_eta(seconds: Any) -> str | None:
    try:
        value = float(seconds)
    except (TypeError, ValueError):  # silent: not a valid value; the fallback stands in
        return None
    if value < 0:
        return None
    total = int(round(value))
    if total < 60:
        return f"{total} s"
    minutes, remainder = divmod(total, 60)
    if minutes < 60:
        return f"{minutes} min {remainder:02d} s"
    hours, minutes = divmod(minutes, 60)
    return f"{hours} h {minutes:02d} min"


def px4_log_download_message(px4_log: Any) -> str:
    """'PX4 log still downloading: <file>, 40 % of 16.0 MB, about 42 s left'."""
    data = px4_log if isinstance(px4_log, dict) else (
        px4_log.model_dump() if hasattr(px4_log, "model_dump") else {}
    )
    parts: list[str] = []
    file = data.get("file")
    if file:
        parts.append(str(file))
    progress = data.get("progress")
    size = data.get("size_bytes")
    if isinstance(progress, (int, float)):
        text = f"{progress * 100:.0f} %"
        if isinstance(size, (int, float)) and size > 0:
            text += f" of {size / 1e6:.1f} MB"
        parts.append(text)
    eta = format_eta(data.get("eta_seconds"))
    if eta is not None:
        parts.append(f"about {eta} left")
    detail = "PX4 log still downloading"
    if parts:
        detail += ": " + ", ".join(parts)
    return detail + "; try again once it is done ('iii flight-data status')"


class FlightDataMonitor:
    """The daemon's last ``flight_data`` status and the flights in the tree."""

    def __init__(
        self,
        *,
        status_reader: Callable[[], dict[str, Any]] | None,
        tree: FlightTree,
        event: EventSink | None = None,
        clock: Callable[[], float] = monotonic,
        stale_seconds: float = STATUS_STALE_SECONDS,
        download_requester: Callable[[list[str], bool], dict[str, Any]] | None = None,
        cut_requester: Callable[..., dict[str, Any]] | None = None,
    ):
        self._reader = status_reader
        # (note) -> the daemon's reply to flight_data_cut.
        self._cut_requester = cut_requester
        # (flights, all) -> the daemon's reply to flight_data_px4_download.
        self._requester = download_requester
        self.tree = tree
        # (category, message, severity, details) -> None; the app wires its
        # operator event log here when none is given.
        self.event_sink = event
        self._clock = clock
        self._stale = stale_seconds
        self._lock = threading.Lock()
        self._raw: dict[str, Any] | None = None
        self._status: FlightDataStatus | None = None
        self._read_at: float | None = None
        self._attempted_at: float | None = None
        self._error: str | None = None
        # The last status changes were derived from (None: no baseline yet).
        self._seen: FlightDataStatus | None = None
        self._seen_error: str | None = None

    # -- reading ---------------------------------------------------------------

    def refresh(self) -> FlightDataStatus | None:
        """Read the daemon now; changes since the last read become events."""
        with self._lock:
            self._attempted_at = self._clock()
        if self._reader is None:
            with self._lock:
                self._error = "the system daemon client has no flight data status"
            return None
        try:
            raw = self._reader()
            if not isinstance(raw, dict):
                raise RuntimeError("the system daemon's flight data status is not an object")
            status = FlightDataStatus.model_validate(raw)
            _judge_px4_reboot(status.px4_reboot)
        except Exception as exc:
            with self._lock:
                self._error = str(exc) or exc.__class__.__name__
                error = self._error
            self._observe_error(error)
            return None
        with self._lock:
            self._raw = raw
            self._status = status
            self._read_at = self._clock()
            self._error = None
        self.tree.locate(root=status.root, profile=status.profile)
        self._observe(status)
        return status

    def status(self, *, max_age_seconds: float | None = None) -> FlightDataStatus | None:
        """The last fresh status.

        With ``max_age_seconds`` the daemon is read again when the status is
        older, unless a read was attempted within that time (a daemon that
        does not answer is not asked again at every call).
        """
        with self._lock:
            now = self._clock()
            age = None if self._read_at is None else now - self._read_at
            attempted = None if self._attempted_at is None else now - self._attempted_at
            status = self._status
        if (
            max_age_seconds is not None
            and (age is None or age > max_age_seconds)
            and (attempted is None or attempted > max_age_seconds)
        ):
            refreshed = self.refresh()
            if refreshed is not None:
                return refreshed
        if age is None or age > self._stale:
            return None
        return status

    def raw(self) -> dict[str, Any] | None:
        """The daemon's object exactly as it sent it (fresh reads only)."""
        with self._lock:
            age = None if self._read_at is None else self._clock() - self._read_at
            return dict(self._raw) if self._raw is not None and age is not None and age <= self._stale else None

    def error(self) -> str | None:
        with self._lock:
            return self._error

    def px4_reboot(self) -> FlightDataPx4Reboot | None:
        """The running or last flight controller reboot (last fresh read)."""
        status = self.status()
        return status.px4_reboot if status is not None else None

    def open_flight_id(self) -> str | None:
        status = self.status()
        return status.flight.id if status is not None and status.flight is not None else None

    # -- gates -----------------------------------------------------------------

    def px4_log_blocking_reason(self) -> str | None:
        """Why a mission start, baseline apply or controller reboot must wait.

        Only the newest log (closed at the last cut) blocks. When the daemon
        cannot be read nothing is refused here: the daemon's own commands
        refuse by themselves and a flight must not depend on this read.
        """
        status = self.status(max_age_seconds=GATE_MAX_AGE_SECONDS)
        if status is None or not status.px4_log.blocking:
            return None
        return px4_log_download_message(status.px4_log)

    # -- operator state ----------------------------------------------------------

    def state(self) -> FlightDataDomainState:
        status = self.status()
        open_id = status.flight.id if status is not None and status.flight is not None else None
        try:
            flights = self.tree.list_flights(open_flight_id=open_id)
        except Exception as exc:  # the listing never breaks the status
            LOGGER.warning("flight listing failed: %s", exc)
            flights = []
        if status is None:
            error = self.error() or "flight data status not read yet"
            return FlightDataDomainState(
                source_label="system_daemon",
                freshness=Freshness.STALE if self._seen is not None else Freshness.UNKNOWN,
                source_availability=SourceAvailability.UNAVAILABLE,
                degraded_reason=error,
                error_reason=error,
                flights=flights,
            )
        return FlightDataDomainState(
            source_label="system_daemon",
            freshness=Freshness.FRESH,
            source_availability=SourceAvailability.AVAILABLE,
            root=status.root,
            profile=status.profile,
            flight=status.flight,
            recording=status.recording,
            px4_link=status.px4_link,
            px4_log=status.px4_log,
            storage=status.storage,
            px4_reboot=status.px4_reboot,
            flights=flights,
        )

    def request_cut(self, note: str | None = None) -> dict[str, Any]:
        """Cut the open flight (the daemon answers once the closed flight is complete)."""
        requester = self._cut_requester
        if requester is None:
            return {"ok": False, "code": "FLIGHT_CUT_REFUSED", "error": "the system daemon client cannot cut flights"}
        try:
            reply = requester(note)
        except Exception as exc:
            return {"ok": False, "code": "FLIGHT_CUT_REFUSED", "error": f"the system daemon did not answer: {exc}"}
        if not isinstance(reply, dict):
            return {"ok": False, "error": "the system daemon's reply is not an object"}
        if reply.get("ok") is False:
            self._emit("flight_data", f"flight cut refused: {reply.get('error')}", "warning", {})
            return reply
        result = reply.get("result") if isinstance(reply.get("result"), dict) else {}
        self._emit("flight_data", f"flight {result.get('closed')} cut; flight {result.get('opened')} open", "info",
                   {"closed": result.get("closed"), "opened": result.get("opened")})
        return {"ok": True, **result}

    def request_px4_download(
        self,
        flights: list[str],
        *,
        all_flights: bool = False,
        px4_logs: list[Any] | None = None,
        list_logs: bool = False,
    ) -> dict[str, Any]:
        """Ask the daemon to download these flights' PX4 logs still on PX4 (answered at once).

        ``px4_logs`` also names PX4 logs (also of no flight); ``list_logs``
        only lists PX4's logs into the request.
        """
        requester = self._requester
        if requester is None:
            return {"ok": False, "code": "PX4_LOG_DOWNLOAD_REFUSED",
                    "error": "the system daemon client cannot request PX4 log downloads"}
        options: dict[str, Any] = {}
        if px4_logs:
            options["px4_logs"] = list(px4_logs)
        if list_logs:
            options["list_logs"] = True
        try:
            reply = requester(list(flights), all_flights, **options)
        except Exception as exc:
            return {"ok": False, "code": "PX4_LOG_DOWNLOAD_REFUSED", "error": f"the system daemon did not answer: {exc}"}
        if not isinstance(reply, dict):
            return {"ok": False, "error": "the system daemon's reply is not an object"}
        if reply.get("ok") is False:
            what = "PX4 log listing" if list_logs else "PX4 log download"
            self._emit("px4_logs", f"{what} refused: {reply.get('error')}", "warning", {})
        else:
            self.refresh()
        return reply

    def timeline(self, flight_id: str) -> FlightTimeline | None:
        return self.tree.timeline(flight_id, open_flight_id=self.open_flight_id())

    def cli_status(self) -> dict[str, Any]:
        """The daemon's object as-is, read now; else why it is unavailable."""
        if self.refresh() is not None:
            raw = self.raw()
            if raw is not None:
                return raw
        return {"available": False, "error": self.error() or "flight data status unavailable"}

    # -- events ----------------------------------------------------------------

    def _emit(self, category: str, message: str, severity: str = "info", details: dict[str, Any] | None = None) -> None:
        if self.event_sink is None:
            return
        try:
            self.event_sink(category, message, severity, details or {})
        except Exception:
            LOGGER.debug("flight data event sink failed", exc_info=True)

    def _observe_error(self, error: str) -> None:
        with self._lock:
            had_status = self._seen is not None and self._seen_error is None
            self._seen_error = error
        if had_status:
            self._emit("flight_data", f"Flight data status unavailable: {error}", "warning")

    def _observe(self, status: FlightDataStatus) -> None:
        with self._lock:
            before = self._seen
            recovered = self._seen_error is not None and before is not None
            self._seen = status
            self._seen_error = None
        if before is None:
            return  # the first read is the baseline
        if recovered:
            self._emit("flight_data", "Flight data status available again")
        for category, message, severity, details in _changes(before, status):
            self._emit(category, message, severity, details)


def _changes(before: FlightDataStatus, after: FlightDataStatus) -> list[tuple[str, str, str, dict[str, Any]]]:
    """Operator events for what changed between two daemon status reads."""
    out: list[tuple[str, str, str, dict[str, Any]]] = []
    old_flight, new_flight = before.flight, after.flight
    if (old_flight.id if old_flight else None) != (new_flight.id if new_flight else None):
        if old_flight is not None:
            flown = "flown" if old_flight.flown or old_flight.takeoffs else "not flown"
            out.append(("flight_data", f"Flight {old_flight.id} closed ({flown})", "info", {"flight_id": old_flight.id}))
        if new_flight is not None:
            reason = f" ({new_flight.start_reason})" if new_flight.start_reason else ""
            out.append(("flight_data", f"Flight {new_flight.id} opened{reason}", "info", {"flight_id": new_flight.id}))
    elif new_flight is not None and old_flight is not None and old_flight.cut_hold != new_flight.cut_hold:
        if new_flight.cut_hold == "mission":
            out.append(("flight_data", "Disarmed during a mission: the flight stays open until the mission ends", "info", {"flight_id": new_flight.id}))
        elif new_flight.cut_hold == "gripper_on_cable":
            out.append(("flight_data", "Disarmed on the cable: the flight stays open until the gripper opens", "info", {"flight_id": new_flight.id}))

    old_rec, new_rec = before.recording, after.recording
    if not old_rec.active and new_rec.active:
        out.append(("recording", f"Recording started: {new_rec.bag_dir or 'bag'}", "info", {"bag": new_rec.bag_dir}))
    elif old_rec.active and not new_rec.active:
        out.append(("recording", f"Recording stopped: {old_rec.bag_dir or 'bag'}", "info", {"bag": old_rec.bag_dir}))
    if new_rec.error and new_rec.error != old_rec.error:
        out.append(("recording", f"Recording error: {new_rec.error}", "warning", {"bag": new_rec.bag_dir}))

    old_log, new_log = before.px4_log, after.px4_log
    if new_log.blocking and not old_log.blocking:
        out.append(("px4_logs", "PX4 log download in progress: arming is denied until it ends "
                    "(restart, shutdown and a mission start wait for it)", "warning",
                    {"file": new_log.file, "flight_id": new_log.flight_id}))
    if _pulled_key(new_log.last_pulled) and _pulled_key(new_log.last_pulled) != _pulled_key(old_log.last_pulled):
        pulled = new_log.last_pulled or {}
        file = pulled.get("file") or "PX4 log"
        flight = pulled.get("flight_id")
        where = f" into flight {flight}" if flight else (" into px4-only (no flight)" if pulled.get("px4_only") else "")
        out.append(("px4_logs", f"PX4 log {file} pulled{where}", "info", dict(pulled)))
    if old_log.blocking and not new_log.blocking:
        out.append(("px4_logs", "PX4 log download ended: arming is allowed again", "info", {"file": old_log.file}))
    if new_log.warning and new_log.warning != old_log.warning:
        out.append(("px4_logs", new_log.warning, "warning", {"at_risk": list(new_log.at_risk)}))
    if (new_log.missing_count or 0) > (old_log.missing_count or 0):
        out.append(("px4_logs", f"{new_log.missing_count - (old_log.missing_count or 0)} PX4 log(s) no longer on "
                    "PX4 before they were pulled (missing)", "warning", {}))
    if new_log.last_error and new_log.last_error != old_log.last_error:
        if after.px4_reboot.planned_link_loss:
            # A listing as PX4 comes back from a planned reboot; the next cut
            # lists again.
            out.append(("px4_logs", f"PX4 log error while the flight controller reboots: {new_log.last_error}",
                        "info", {"file": new_log.file}))
        else:
            out.append(("px4_logs", f"PX4 log error: {new_log.last_error}", "warning", {"file": new_log.file}))

    out += _px4_link_and_reboot_changes(before, after)
    return out


def _judge_px4_reboot(reboot: FlightDataPx4Reboot, timeout_seconds: float = PX4_REBOOT_TIMEOUT_SECONDS) -> None:
    """The Runtime API's view: a reboot running past the timeout is overdue."""
    reboot.timeout_seconds = timeout_seconds
    elapsed = reboot.elapsed_seconds
    reboot.overdue = bool(reboot.active) and elapsed is not None and elapsed >= timeout_seconds


def px4_reboot_stage(reboot: FlightDataPx4Reboot | None) -> str:
    """The reboot's stage for messages: 'link dropped, waiting for PX4's heartbeat', ..."""
    if reboot is None:
        return "unknown"
    return {
        "sending": "requested",
        "rebooting": "requested, waiting for the link to drop",
        "returning": "link dropped, waiting for PX4's heartbeat",
        "parameters": "heartbeat back, waiting for PX4's parameters",
        "done": "done",
        "failed": "failed",
        "idle": "idle",
    }.get(str(reboot.state), str(reboot.state).replace("_", " "))


def annotate_px4_reboot(vehicle: Any, reboot: FlightDataPx4Reboot | None) -> None:
    """Mark the fused vehicle state while a planned reboot runs.

    The state stays what it is (stale or degraded, so dangerous commands and
    runtime mutations stay refused); its reason names the reboot instead of a
    bare lost link, and ``latest["px4_reboot"]`` carries the reboot, so the
    operator sees a planned reboot rather than a fault.
    """
    if reboot is None or not reboot.active:
        return
    latest = getattr(vehicle, "latest", None)
    if isinstance(latest, dict):
        latest["px4_reboot"] = reboot.model_dump(mode="json")
    if reboot.overdue:
        prefix = (f"flight controller reboot overdue ({_seconds_text(reboot.elapsed_seconds)}, "
                  f"{px4_reboot_stage(reboot)})")
    else:
        prefix = f"flight controller rebooting (planned, {px4_reboot_stage(reboot)})"
    reason = getattr(vehicle, "degraded_reason", None)
    if reason:
        vehicle.degraded_reason = f"{prefix}: {reason}"


def _seconds_text(seconds: float | None) -> str:
    return f"{seconds:.0f} s" if isinstance(seconds, (int, float)) else "an unknown time"


def _px4_link_and_reboot_changes(
    before: FlightDataStatus, after: FlightDataStatus
) -> list[tuple[str, str, str, dict[str, Any]]]:
    """The PX4 link's loss is a warning, unless a planned reboot explains it."""
    out: list[tuple[str, str, str, dict[str, Any]]] = []
    old_link, new_link = before.px4_link, after.px4_link
    old, new = before.px4_reboot, after.px4_reboot
    same = old.id is not None and old.id == new.id
    details: dict[str, Any] = {"px4_reboot_id": new.id, "state": new.state} if new.id is not None else {}
    link_error = f": {new_link.error}" if new_link.error else ""

    if new.active and not (same and old.active):
        forced = " (--force)" if new.forced else ""
        out.append(("px4_reboot", f"Flight controller reboot requested{forced}: PX4's link drops and returns "
                    "as part of it", "info", dict(details)))

    lost = old_link.connected is True and new_link.connected is False
    back = old_link.connected is False and new_link.connected is True
    # The link's loss is the reboot's while it runs; its return also when the
    # reboot finished in the same read.
    if lost:
        if new.planned_link_loss:
            out.append(("px4_link", f"PX4's link dropped: the flight controller is rebooting (planned, "
                        f"{px4_reboot_stage(new)})", "info", dict(details)))
        else:
            out.append(("px4_link", f"The daemon lost the PX4 link{link_error}", "warning", {}))
    elif back:
        if new.planned_link_loss or (same and old.planned_link_loss and new.state == "done"):
            out.append(("px4_link", "PX4's heartbeat is back after the reboot", "info", dict(details)))
        else:
            out.append(("px4_link", "The daemon's PX4 link is connected", "info", {}))

    if new.overdue and not (same and old.overdue):
        out.append(("px4_reboot", f"The flight controller reboot has run {_seconds_text(new.elapsed_seconds)} "
                    f"(timeout {_seconds_text(new.timeout_seconds)}) and PX4 is not back "
                    f"({px4_reboot_stage(new)}); check the flight controller (power, link) or power-cycle it",
                    "warning", dict(details)))

    # Finished since the last read (or started and finished in between).
    finished = new.state in PX4_REBOOT_FINISHED_STATES and new.id is not None and (
        not same or old.state not in PX4_REBOOT_FINISHED_STATES
    )
    if finished:
        no_link = new_link.connected is False
        if new.state == "done":
            out.append(("px4_reboot", f"Flight controller reboot done: PX4 is back with its parameters after "
                        f"{_seconds_text(new.seconds)}", "info", {**details, "seconds": new.seconds}))
            if no_link and not lost:
                out.append(("px4_link", f"The daemon lost the PX4 link after the flight controller reboot{link_error}",
                            "warning", {}))
        else:
            tail = f"; the daemon has no PX4 link{link_error}" if no_link and not lost else ""
            out.append(("px4_reboot", f"Flight controller reboot failed after {_seconds_text(new.seconds)}: "
                        f"{new.error or new.detail or 'unknown error'}{tail}", "warning",
                        {**details, "seconds": new.seconds, "error": new.error}))
    return out


def _pulled_key(pulled: dict[str, Any] | None) -> tuple | None:
    if not pulled:
        return None
    return (pulled.get("file"), pulled.get("flight_id"), pulled.get("at"))


class FlightDataCommandHandlers:
    """Read-only ``flight_data.status`` and ``flight_data.list``; ``flight_data.cut``
    (``{"note": ...}``): the operator's cut, answered once the closed flight is complete."""

    def __init__(self, *, monitor: FlightDataMonitor, event_log: RuntimeEventLog):
        self.monitor = monitor
        self.event_log = event_log

    def register(self, registry: DispatchRegistry) -> None:
        for command_id, summary in (
            (CommandId.FLIGHT_DATA_STATUS.value, "The system daemon's flight data status"),
            (CommandId.FLIGHT_DATA_LIST.value, "The flights on the runtime host"),
        ):
            registry.register_action(
                command_id,
                self.handle,
                permission=HandlerPermission.READ_ONLY,
                transport="system_daemon",
                summary=summary,
            )
        registry.register_action(
            CommandId.FLIGHT_DATA_CUT.value,
            self.handle,
            permission=HandlerPermission.MUTATING,
            transport="system_daemon",
            summary="Cut the open flight: close it cleanly and open the next (never while armed)",
        )

    def handle(self, request: CommandRequest) -> ActionStartResponse:
        try:
            if request.command_id == CommandId.FLIGHT_DATA_CUT.value:
                note = (request.parameters or {}).get("note")
                reply = self.monitor.request_cut(str(note) if note else None)
                if not reply.get("ok"):
                    return self._reject(request, str(reply.get("error") or "the flight cut was refused"))
                return self._ok(request, {key: value for key, value in reply.items() if key != "ok"})
            if request.command_id == CommandId.FLIGHT_DATA_STATUS.value:
                return self._ok(request, {"flight_data": self.monitor.cli_status()})
            if request.command_id == CommandId.FLIGHT_DATA_LIST.value:
                self.monitor.status(max_age_seconds=GATE_MAX_AGE_SECONDS)
                flights = self.monitor.state().flights
                return self._ok(request, {"flights": [flight.model_dump(mode="json") for flight in flights]})
        except Exception as exc:
            return self._reject(request, str(exc))
        return self._reject(request, "unsupported flight data command")

    def _ok(self, request: CommandRequest, result: dict[str, Any]) -> ActionStartResponse:
        return ActionStartResponse(
            request_id=request.request_id,
            command_id=request.command_id,
            accepted=True,
            started=False,
            result=result,
        )

    def _reject(self, request: CommandRequest, reason: str) -> ActionStartResponse:
        self.event_log.record_command_decision(
            command_id=request.command_id,
            request_id=request.request_id,
            accepted=False,
            reason=reason,
            source=EventSource.RUNTIME,
            client_label=request.client_label,
            mutating=False,
        )
        return ActionStartResponse(
            request_id=request.request_id,
            command_id=request.command_id,
            accepted=False,
            message=reason,
            rejection=CommandRejection(
                code=ErrorCode.HANDLER_UNAVAILABLE,
                message=reason,
                request_id=request.request_id,
                command_id=request.command_id,
                retryable=True,
            ),
        )


def register_flight_data_command_handlers(
    registry: DispatchRegistry, *, monitor: FlightDataMonitor, event_log: RuntimeEventLog
) -> FlightDataCommandHandlers:
    handlers = FlightDataCommandHandlers(monitor=monitor, event_log=event_log)
    handlers.register(registry)
    return handlers

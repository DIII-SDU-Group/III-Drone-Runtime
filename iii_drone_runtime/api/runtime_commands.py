"""Daemon-backed runtime-control command handlers.

The system daemon decides, for every entry point alike (``iii system``, this
API and the GUI, the MCP), which lifecycle command is refused in flight
(arming audit D1; docs/supervision-and-process-management.md, "Refused in
flight"): the whole-stack stop and restart, every shutdown and stopping the
DDS agent or the arming authority while PX4 reports the aircraft armed or in
the air on ``real`` and ``opti_track``. Boot, start and selected-node
commands are in-flight recovery actions and never refused. This API adds no
gate of its own: it passes ``force`` (which overrides only a vehicle state
PX4 has not reported) and returns the daemon's refusal with its
``refusals`` and ``overridable``.
"""

from __future__ import annotations

from collections.abc import Callable
import contextlib
import inspect
from typing import Any, Protocol

from iii_drone_contracts import (
    ActionStartResponse,
    CommandId,
    CommandRejection,
    CommandRequest,
    ErrorCode,
    EventSource,
    HandlerPermission,
)

from ..daemon.client import DaemonCommandRefused

from .arming_holds import PARAMETER_COLD_RESTART
from .dispatch import DispatchRegistry
from .events import RuntimeEventLog

RUNTIME_READ_ONLY_COMMANDS = {
    CommandId.RUNTIME_STATUS.value,
    CommandId.RUNTIME_LIST_ENTITIES.value,
    CommandId.RUNTIME_LIST_SERVICES.value,
}

RUNTIME_MUTATING_COMMANDS = {
    CommandId.RUNTIME_BOOT.value,
    CommandId.RUNTIME_SYSTEM_START.value,
    CommandId.RUNTIME_START.value,
    CommandId.RUNTIME_STOP.value,
    CommandId.RUNTIME_RESTART.value,
    CommandId.RUNTIME_PARAMETER_COLD_RESTART.value,
    CommandId.RUNTIME_SHUTDOWN.value,
    CommandId.RUNTIME_SERVICE_START.value,
    CommandId.RUNTIME_SERVICE_STOP.value,
    CommandId.RUNTIME_SERVICE_RESTART.value,
}


# The parameter cold restart's hold covers the cold restart (the daemon's
# client timeout) and the activation write after it.
PARAMETER_COLD_RESTART_HOLD_TIMEOUT_S = 300.0


def daemon_stop_refusal(
    daemon_client: Any, operation: str, *, force: bool = False, operation_id: str | None = None
) -> dict[str, Any] | None:
    """The daemon's in-flight refusal of its own stop or restart (``lifecycle_check``), or None.

    systemd, not the daemon, stops it, so the daemon is asked first. A daemon
    that is not running has nothing to protect; one that does not answer
    leaves the vehicle state unknown, which ``force`` overrides.
    """
    try:
        running = bool(daemon_client.ping())
    except Exception:
        running = False
    if not running:
        return None
    try:
        # Announced: the daemon logs who asks for its stop and names them when it stops.
        daemon_client.lifecycle_check(operation, force=force, announce=True, operation_id=operation_id)
    except DaemonCommandRefused as exc:
        return {"message": str(exc), **exc.details()}
    except Exception as exc:
        if force:
            return None
        return {
            "message": (
                f"the system daemon did not answer the in-flight check ({exc}), so the aircraft's state is "
                "unknown; pass force when you know the aircraft is disarmed on the ground"
            ),
            "overridable": True,
        }
    return None


# Bringing the system up against a flight controller that is configured for
# another profile is refused; stopping and shutting down never are.
PX4_BASELINE_GATED_COMMANDS = {
    CommandId.RUNTIME_BOOT.value,
    CommandId.RUNTIME_SYSTEM_START.value,
    CommandId.RUNTIME_START.value,
}


class RuntimeLifecycleListener(Protocol):
    """Told about every runtime lifecycle command this API runs.

    ``command_started`` may return notes for the command's result;
    ``command_finished`` follows in every case.
    """

    def command_started(self, command_id: str) -> dict[str, Any] | None: ...

    def command_finished(self, command_id: str) -> None: ...


def _accepts_progress(method: Callable[..., Any]) -> bool:
    """Whether a daemon client method takes the lifecycle progress fields (``operation_id``, ...)."""
    try:
        parameters = inspect.signature(method).parameters.values()
    except (TypeError, ValueError):  # silent: not a valid value; the fallback stands in
        return False
    return any(
        parameter.kind is inspect.Parameter.VAR_KEYWORD or parameter.name == "operation_id"
        for parameter in parameters
    )


def lifecycle_source(client_label: str | None) -> str:
    """Who asked for a lifecycle operation, in the operation's progress."""
    label = (client_label or "").lower()
    if "cli" in label:
        return "cli"
    if "mcp" in label:
        return "mcp"
    return "gui" if label else "runtime-api"


def runtime_command_permission(command_id: str) -> str:
    if command_id in RUNTIME_READ_ONLY_COMMANDS:
        return "read_only"
    if command_id in RUNTIME_MUTATING_COMMANDS:
        return "mutating"
    return "unknown"


def _handler_permission(command_id: str) -> HandlerPermission:
    if command_id in RUNTIME_READ_ONLY_COMMANDS:
        return HandlerPermission.READ_ONLY
    if command_id in RUNTIME_MUTATING_COMMANDS:
        return HandlerPermission.RUNTIME_MUTATION
    return HandlerPermission.MUTATING


class RuntimeCommandHandlers:
    def __init__(
        self,
        *,
        daemon_client: Any,
        event_log: RuntimeEventLog,
        configuration_controller: Any | None = None,
        px4_baseline_rejection: Callable[[], str | None] | None = None,
        lifecycle_listener: RuntimeLifecycleListener | None = None,
        status_extras: Callable[[], dict[str, Any]] | None = None,
        arming_holds: Any | None = None,
    ):
        self.status_extras = status_extras
        self.daemon_client = daemon_client
        self.event_log = event_log
        # The parameter cold restart's hold across its whole sequence.
        self.arming_holds = arming_holds
        self.configuration_controller = configuration_controller
        self.px4_baseline_rejection = px4_baseline_rejection
        self.lifecycle_listener = lifecycle_listener

    def register(self, registry: DispatchRegistry) -> None:
        for command_id in sorted(
            RUNTIME_READ_ONLY_COMMANDS | RUNTIME_MUTATING_COMMANDS
        ):
            registry.register_action(
                command_id,
                self.handle,
                permission=_handler_permission(command_id),
                transport="runtime_daemon",
                summary=f"Runtime daemon command {command_id}",
            )

    def handle(self, request: CommandRequest) -> ActionStartResponse:
        permission = runtime_command_permission(request.command_id)
        mutating = permission == "mutating"
        self.event_log.record_command_request(
            command_id=request.command_id,
            request_id=request.request_id,
            source=EventSource.RUNTIME,
            client_label=request.client_label,
            mutating=mutating,
        )
        if mutating:
            rejection_reason = None
            if (
                self.px4_baseline_rejection is not None
                and request.command_id in PX4_BASELINE_GATED_COMMANDS
            ):
                rejection_reason = self.px4_baseline_rejection()
            if rejection_reason is not None:
                self.event_log.record_command_decision(
                    command_id=request.command_id,
                    request_id=request.request_id,
                    accepted=False,
                    reason=rejection_reason,
                    source=EventSource.RUNTIME,
                    client_label=request.client_label,
                    mutating=True,
                )
                return ActionStartResponse(
                    request_id=request.request_id,
                    command_id=request.command_id,
                    accepted=False,
                    started=False,
                    message=rejection_reason,
                    result={"permission": permission},
                )

        notes: dict[str, Any] = {}
        listener = self.lifecycle_listener if mutating else None
        try:
            if listener is not None:
                notes = listener.command_started(request.command_id) or {}
            result = self._execute(
                request.command_id,
                request.parameters,
                request_id=request.request_id,
                source=lifecycle_source(request.client_label),
            )
        except DaemonCommandRefused as exc:
            # The daemon refuses boot, start, restart and shutdown while the
            # newest PX4 log downloads; its message names the file, the
            # progress and the time left.
            self.event_log.record_command_decision(
                command_id=request.command_id,
                request_id=request.request_id,
                accepted=False,
                reason=str(exc),
                source=EventSource.RUNTIME,
                client_label=request.client_label,
                mutating=mutating,
                details=exc.details(),
            )
            return ActionStartResponse(
                request_id=request.request_id,
                command_id=request.command_id,
                accepted=False,
                started=False,
                message=str(exc),
                rejection=CommandRejection(
                    code=ErrorCode.CONFLICT,
                    message=str(exc),
                    request_id=request.request_id,
                    command_id=request.command_id,
                    details=exc.details(),
                    retryable=True,
                ),
                result={"permission": permission, **exc.details(), **notes},
            )
        except Exception as exc:
            self.event_log.record_command_decision(
                command_id=request.command_id,
                request_id=request.request_id,
                accepted=False,
                reason=str(exc),
                source=EventSource.RUNTIME,
                client_label=request.client_label,
                mutating=mutating,
            )
            return ActionStartResponse(
                request_id=request.request_id,
                command_id=request.command_id,
                accepted=False,
                started=False,
                message=str(exc),
                result={"permission": permission, **notes},
            )
        finally:
            if listener is not None:
                listener.command_finished(request.command_id)

        if isinstance(result, dict) and result.get("success") is False:
            reason = str(
                result.get("error")
                or result.get("degraded_reason")
                or f"{request.command_id} did not complete successfully"
            )
            self.event_log.record_command_decision(
                command_id=request.command_id,
                request_id=request.request_id,
                accepted=False,
                reason=reason,
                source=EventSource.RUNTIME,
                client_label=request.client_label,
                mutating=mutating,
            )
            return ActionStartResponse(
                request_id=request.request_id,
                command_id=request.command_id,
                accepted=False,
                started=False,
                message=reason,
                result={"permission": permission, "daemon": result, **notes},
            )

        if mutating:
            self.event_log.record_command_decision(
                command_id=request.command_id,
                request_id=request.request_id,
                accepted=True,
                reason=None,
                source=EventSource.RUNTIME,
                client_label=request.client_label,
                mutating=True,
            )
        return ActionStartResponse(
            request_id=request.request_id,
            command_id=request.command_id,
            accepted=True,
            started=False,
            result={"permission": permission, "daemon": result, **notes},
        )

    def _lifecycle(self, method_name: str, *args: Any, progress: dict[str, Any] | None = None, **kwargs: Any) -> Any:
        """A daemon lifecycle call, with its progress fields when the client takes them.

        The operation id is the request id, so the reply, the GUI's state and
        the CLI name the same operation.
        """
        method = getattr(self.daemon_client, method_name)
        if progress and _accepts_progress(method):
            kwargs.update({key: value for key, value in progress.items() if value is not None})
        return method(*args, **kwargs)

    def _execute(
        self,
        command_id: str,
        parameters: dict[str, Any],
        *,
        request_id: str,
        source: str | None = None,
    ) -> Any:
        progress = {"operation_id": request_id, "source": source}
        if command_id == CommandId.RUNTIME_BOOT.value:
            return self._lifecycle("boot", parameters.get("profile", "sim"), progress=progress)
        if command_id == CommandId.RUNTIME_SYSTEM_START.value:
            return self._system_start(
                request_id=request_id, profile=str(parameters.get("profile", "sim")), source=source
            )
        if command_id == CommandId.RUNTIME_START.value:
            return self._start(
                activate=bool(parameters.get("activate", True)),
                select_nodes=list(parameters.get("select_nodes", [])),
                include_dependencies=bool(
                    parameters.get("include_dependencies", False)
                ),
                progress=progress,
            )
        # Passed only when set: an older daemon client takes no ``force``.
        forced: dict[str, Any] = {"force": True} if parameters.get("force") is True else {}
        if command_id == CommandId.RUNTIME_STOP.value:
            stop_arguments: dict[str, Any] = dict(forced)
            reason = parameters.get("reason")
            if isinstance(reason, str) and reason.strip():
                # Why the system stopped: the daemon logs it.
                stop_arguments["reason"] = reason.strip()
            return self._lifecycle(
                "stop",
                cleanup=parameters.get("cleanup", True),
                select_nodes=parameters.get("select_nodes", []),
                include_dependencies=parameters.get("include_dependencies", False),
                progress=progress,
                **stop_arguments,
            )
        if command_id == CommandId.RUNTIME_RESTART.value:
            return self._lifecycle(
                "restart",
                cold=parameters.get("cold", False),
                select_nodes=parameters.get("select_nodes", []),
                include_dependencies=parameters.get("include_dependencies", False),
                progress=progress,
                **forced,
            )
        if command_id == CommandId.RUNTIME_PARAMETER_COLD_RESTART.value:
            return self._parameter_cold_restart(progress=progress)
        if command_id == CommandId.RUNTIME_SHUTDOWN.value:
            return self._lifecycle(
                "shutdown",
                select_nodes=parameters.get("select_nodes", []),
                include_dependencies=parameters.get("include_dependencies", False),
                progress=progress,
                **forced,
            )
        if command_id == CommandId.RUNTIME_STATUS.value:
            status = self._read_status_snapshot()
            if self.status_extras is not None and isinstance(status, dict):
                # The runtime's own view beside the daemon's (III's state):
                # what `iii system status` reads.
                # The daemon's own reply wins where both carry a key.
                status = {**self.status_extras(), **status}
            return status
        if command_id == CommandId.RUNTIME_LIST_ENTITIES.value:
            status = self._read_status_snapshot()
            managed_nodes = (
                status.get("managed_nodes") or self.daemon_client.list_nodes()
            )
            return {"managed_nodes": managed_nodes}
        if command_id == CommandId.RUNTIME_LIST_SERVICES.value:
            status = self._read_status_snapshot()
            services = status.get("services") or self.daemon_client.list_services()
            return {"services": services}
        if command_id == CommandId.RUNTIME_SERVICE_START.value:
            return self._lifecycle("service_start", parameters["service_id"], progress=progress)
        if command_id == CommandId.RUNTIME_SERVICE_STOP.value:
            return self._lifecycle("service_stop", parameters["service_id"], progress=progress, **forced)
        if command_id == CommandId.RUNTIME_SERVICE_RESTART.value:
            return self._lifecycle("service_restart", parameters["service_id"], progress=progress, **forced)
        raise ValueError(f"unsupported runtime command: {command_id}")

    def _hold(self, name: str, reason: str, *, timeout_s: float):
        """A required operation hold (refuses when the authority is unreachable)."""
        if self.arming_holds is None:
            return contextlib.nullcontext()
        return self.arming_holds.holding(name, reason, timeout_s=timeout_s, required=True)

    def _read_status_snapshot(self) -> dict[str, Any]:
        """Use the daemon's bounded read path without joining its mutation queue."""

        runtime_status = getattr(self.daemon_client, "runtime_status", None)
        if callable(runtime_status):
            return runtime_status()
        return self.daemon_client.status()

    def _system_start(self, *, request_id: str, profile: str, source: str | None = None) -> dict[str, Any]:
        stages: list[dict[str, Any]] = []

        def record(
            stage: str, status: str, detail: str, result: dict[str, Any] | None = None
        ) -> None:
            stage_result = {
                "stage": stage,
                "status": status,
                "detail": detail,
                "result": result or {},
            }
            stages.append(stage_result)
            self.event_log.record_command_progress(
                command_id=CommandId.RUNTIME_SYSTEM_START.value,
                request_id=request_id,
                stage=stage,
                status=status,
                detail=detail,
                result=result,
            )

        initial = self.daemon_client.status()
        record("status", "complete", "Read current supervised system state.", initial)
        if not initial.get("booted"):
            boot = self._lifecycle(
                "boot",
                profile,
                progress={"operation_id": f"{request_id}-boot", "source": source,
                          "title": f"Start aircraft system: boot ({profile})"},
            )
            record(
                "boot",
                "complete",
                f"Booted canonical {profile!r} system profile.",
                boot,
            )
        else:
            record("boot", "skipped", "System was already booted.")

        after_boot = self.daemon_client.status()
        if not after_boot.get("active"):
            started = self._start(
                activate=True,
                select_nodes=[],
                include_dependencies=False,
                progress={"operation_id": f"{request_id}-start", "source": source,
                          "title": "Start aircraft system: start"},
            )
            record(
                "start",
                "complete",
                "Started services and activated managed lifecycle nodes.",
                started,
            )
        else:
            record("start", "skipped", "Managed system was already active.")

        final = self.daemon_client.status()
        services = final.get("services") or {}
        unready_services = sorted(
            service_id
            for service_id, service in services.items()
            if isinstance(service, dict) and service.get("ready") is False
        )
        degraded_reason = final.get("degraded_reason")
        ready = bool(
            final.get("booted")
            and final.get("active")
            and not unready_services
            and not degraded_reason
        )
        final_status = "complete" if ready else "degraded"
        detail = (
            "Aircraft system is ready."
            if ready
            else "Aircraft system started with degraded or incomplete readiness."
        )
        record("readiness", final_status, detail, final)
        return {
            "success": ready,
            "ready": ready,
            "profile": final.get("profile") or profile,
            "unready_services": unready_services,
            "degraded_reason": degraded_reason,
            "stages": stages,
            "status": final,
        }

    def _start(
        self,
        *,
        activate: bool,
        select_nodes: list[str],
        include_dependencies: bool,
        progress: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        """Start the stack, exactly as the local ``iii system start`` does.

        A start never confirms pending boot-only values: a stack start keeps
        every node's process, and a node reads a boot-only value only when its
        process starts, so the nodes still hold the value they booted with.
        The values stay pending until a cold restart of III
        (``runtime.parameter_cold_restart``), which confirms them.
        """
        return self._lifecycle(
            "start",
            activate=activate,
            select_nodes=select_nodes,
            include_dependencies=include_dependencies,
            progress=progress,
        )

    def _parameter_cold_restart(self, *, progress: dict[str, Any] | None = None) -> dict[str, Any]:
        """Restart III cold so every process reads the pending boot-only values.

        A boot-only value (``constant``: restart scope ``runtime``;
        ``static``: ``node``) is read only when a node's process starts, from
        the active parameter set resolved when III booted: a lifecycle stop
        and start keeps every parameter a node declared, and a respawned
        process reuses the parameter file of its boot. So the command is a
        cold full restart of III (the daemon's ``restart --cold`` without
        ``--select-nodes``: shutdown and boot, the open flight continues,
        then a whole start), after which every managed node runs from the
        active set and the configuration server confirms the pending values
        from a fresh readback of the whole graph. The configuration server is
        a boot-level entity and is restarted with the boot like the DDS agent
        and the arming authority; its journal session and revision continue
        across the restart. The stack runs afterwards, also when it was
        stopped. Gated like every constant write: the aircraft disarmed and
        landed, no mission or custom operation.
        """
        if self.configuration_controller is None:
            raise RuntimeError("configuration controller is unavailable")
        manifest = self.configuration_controller.manifest()
        if not manifest.status.configuration_server_available:
            raise RuntimeError("configuration server is unavailable")
        if not manifest.status.pending_restart:
            raise RuntimeError("no constant parameter changes are pending")
        permission = self.configuration_controller.parameter_cold_restart_permission()
        if not permission.allowed:
            raise RuntimeError("; ".join(permission.reasons))
        status = self.daemon_client.status()
        if not status.get("booted", True):
            raise RuntimeError("III is not booted")

        # One operation in the progress (the GUI and the CLI): the daemon's
        # cold restart, held open for this API's own last step.
        held = bool(progress) and _accepts_progress(self.daemon_client.restart) and hasattr(
            self.daemon_client, "lifecycle_progress_update"
        )
        restart_progress = (
            {**(progress or {}), "title": "Apply pending constants", "hold_open": True} if held else None
        )
        operation_id = (restart_progress or {}).get("operation_id")

        def confirm(state: str, detail: str, finish: dict[str, Any] | None = None) -> None:
            if not held or not operation_id:
                return
            try:
                self.daemon_client.lifecycle_progress_update(
                    operation_id,
                    steps=[{"key": "confirm", "label": "Confirm the pending constants", "phase": "Confirm",
                            "state": state, "detail": detail}],
                    finish=finish,
                )
            except Exception:  # noqa: BLE001 - the progress never fails the command
                pass  # silent: a status read never fails; the fallback stands in

        # Arming is held across the whole sequence (arming audit L8): the
        # cold restart and the activation write after it. The authority
        # restarts with III; the hold is sent again once it is back. Without
        # a reachable authority nothing is changed.
        with self._hold(
            PARAMETER_COLD_RESTART,
            "parameter cold restart running",
            timeout_s=PARAMETER_COLD_RESTART_HOLD_TIMEOUT_S,
        ):
            restarted = self._lifecycle(
                "restart",
                cold=True,
                select_nodes=[],
                include_dependencies=False,
                progress=restart_progress,
            )
            if isinstance(restarted, dict) and restarted.get("success") is False:
                raise RuntimeError(
                    str(restarted.get("error") or "the cold restart of III did not complete")
                )
            confirm("running", "reading the whole graph back")
            try:
                activated = self.configuration_controller.activate_pending_boot_parameters()
            except Exception as exc:
                confirm("failed", f"{exc}; stopping the stack",
                        finish={"ok": False, "error": f"the constants could not be confirmed: {exc}"})
                self.daemon_client.stop(
                    cleanup=True,
                    select_nodes=[],
                    include_dependencies=False,
                )
                raise
        manifest = self.configuration_controller.manifest()
        if manifest.status.pending_restart:
            confirm("failed", "boot parameters remain pending after the restart",
                    finish={"ok": False, "error": "III restarted but boot parameters remain pending"})
            raise RuntimeError(
                "III restarted but boot parameters remain pending"
            )
        confirm("done", "the pending constants are in force",
                finish={"ok": True, "result": "The pending constants are in force."})
        return {
            "success": True,
            "cold_restart": restarted,
            "activation": activated,
            "confirmed_pending_restart": False,
        }


def register_runtime_command_handlers(
    registry: DispatchRegistry,
    *,
    daemon_client: Any,
    event_log: RuntimeEventLog,
    configuration_controller: Any | None = None,
    px4_baseline_rejection: Callable[[], str | None] | None = None,
    lifecycle_listener: RuntimeLifecycleListener | None = None,
    status_extras: Callable[[], dict[str, Any]] | None = None,
    arming_holds: Any | None = None,
) -> RuntimeCommandHandlers:
    handlers = RuntimeCommandHandlers(
        daemon_client=daemon_client,
        event_log=event_log,
        configuration_controller=configuration_controller,
        px4_baseline_rejection=px4_baseline_rejection,
        lifecycle_listener=lifecycle_listener,
        status_extras=status_extras,
        arming_holds=arming_holds,
    )
    handlers.register(registry)
    return handlers

"""Typed operator intent commands for mission-owned recharge behavior."""

from __future__ import annotations

import logging
import time
from typing import Any, Callable, Protocol

from iii_drone_contracts import (
    ActionStartResponse,
    CommandId,
    CommandRejection,
    CommandRequest,
    ErrorCode,
    EventSource,
    HandlerPermission,
)

from .dispatch import DispatchRegistry
from .events import RuntimeEventLog
from ..ros_services import create_reentrant_client, wait_for_service_response


LOGGER = logging.getLogger("iii_drone_runtime.mission_intents")


INTENT_COMMANDS = {
    CommandId.MISSION_RECHARGE_NOW.value: (
        "/mission/inspection_demo/trigger_recharge_now",
        {"inspection_demo"},
        True,
    ),
    CommandId.MISSION_STAY_ON_CABLE.value: (
        "/mission/cable_charging/stay_on_cable",
        {"cable_charging"},
        None,
    ),
    CommandId.MISSION_LEAVE_CABLE_NOW.value: (
        "/mission/cable_charging/interrupt_recharging_now",
        {"cable_charging"},
        True,
    ),
    # The OptiTrack and field flight cycles hover in their takeoff mode until
    # the operator proceeds (they land after 60 s without). Each mission has
    # its own service; the active mode picks it (PROCEED_SERVICES).
    CommandId.MISSION_PROCEED.value: (
        "/mission/opti_track/proceed",
        {"ot_cycle_takeoff", "field_cycle_takeoff"},
        True,
    ),
}

# Intents whose service depends on the active mode: {command: {mode: service}}.
# A mode not listed uses the service in INTENT_COMMANDS.
MODE_INTENT_SERVICES = {
    CommandId.MISSION_PROCEED.value: {
        "ot_cycle_takeoff": "/mission/opti_track/proceed",
        "field_cycle_takeoff": "/mission/field/proceed",
    },
}


class MissionIntentServiceAdapter(Protocol):
    def set_intent(self, service_name: str, value: bool) -> dict[str, Any]:
        ...


class RosMissionIntentServiceAdapter:
    def __init__(self, *, node_provider: Callable[[], Any | None]):
        self.node_provider = node_provider
        self._clients: dict[str, Any] = {}

    def set_intent(self, service_name: str, value: bool) -> dict[str, Any]:
        from std_srvs.srv import SetBool

        node = self.node_provider()
        if node is None:
            raise RuntimeError("runtime ROS node is unavailable")
        client = self._clients.get(service_name)
        if client is None:
            client = create_reentrant_client(node, SetBool, service_name)
            self._clients[service_name] = client
        if not client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f"mission intent service unavailable: {service_name}")
        request = SetBool.Request()
        request.data = value
        response = wait_for_service_response(
            client,
            request,
            timeout_sec=2.0,
            label=f"mission intent service: {service_name}",
        )
        return {
            "success": bool(response.success),
            "message": str(response.message),
            "service_name": service_name,
            "value": value,
            "lifecycle": "acknowledged_onboard" if response.success else "rejected",
        }


class MissionIntentCommandHandlers:
    def __init__(
        self,
        *,
        mission_state_provider: Callable[[], Any],
        service: MissionIntentServiceAdapter,
        event_log: RuntimeEventLog,
        confirmation_timeout_s: float = 3.0,
        confirmation_poll_s: float = 0.05,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ):
        self.mission_state_provider = mission_state_provider
        self.service = service
        self.event_log = event_log
        self.confirmation_timeout_s = confirmation_timeout_s
        self.confirmation_poll_s = confirmation_poll_s
        self.clock = clock
        self.sleep = sleep

    def register(self, registry: DispatchRegistry) -> None:
        for command_id in INTENT_COMMANDS:
            registry.register_action(
                command_id,
                self.handle,
                permission=HandlerPermission.MUTATING,
                transport="ros_service",
                summary=f"Mission intent {command_id}",
            )

    def handle(self, request: CommandRequest) -> ActionStartResponse:
        service_name, valid_modes, fixed_value = INTENT_COMMANDS[request.command_id]
        mission = self.mission_state_provider()
        active_mode = next((mode.mode_key for mode in mission.modes if mode.active), "")
        if mission.freshness != "fresh":
            return self._reject(request, "mission phase state is stale or unavailable", ErrorCode.STALE_STATE)
        if active_mode not in valid_modes:
            return self._reject(
                request,
                f"{request.command_id} is not valid during mission phase '{active_mode or 'none'}'",
                ErrorCode.FORBIDDEN,
            )
        service_name = MODE_INTENT_SERVICES.get(request.command_id, {}).get(active_mode, service_name)
        value = fixed_value if fixed_value is not None else bool(request.parameters.get("value", True))
        sequence_before = _onboard_intent_sequence(mission, service_name)
        try:
            result = self.service.set_intent(service_name, value)
        except TimeoutError as exc:
            # The onboard mission can apply an intent whose service response
            # never reaches this client (HIL qualification hil-20261003T111217Z:
            # Leave Cable started 0.3 s after the request; the response timed
            # out). Its status carries each intent's onboard sequence: a newer
            # one is the onboard acknowledgement.
            result = self._confirm_from_mission_status(service_name, value, sequence_before)
            if result is None:
                return self._reject(request, str(exc), ErrorCode.HANDLER_UNAVAILABLE)
            LOGGER.warning(
                "mission intent %s: %s; onboard mission status confirms it (seq %d -> %d)",
                service_name,
                exc,
                sequence_before,
                result["sequence_id"],
            )
        except Exception as exc:
            return self._reject(request, str(exc), ErrorCode.HANDLER_UNAVAILABLE)
        if not result.get("success", False):
            return self._reject(request, result.get("message", "onboard intent rejected"), ErrorCode.FORBIDDEN)
        return ActionStartResponse(
            request_id=request.request_id,
            command_id=request.command_id,
            accepted=True,
            started=False,
            result={"intent": result},
        )

    def _confirm_from_mission_status(
        self,
        service_name: str,
        value: bool,
        sequence_before: int,
    ) -> dict[str, Any] | None:
        deadline = self.clock() + self.confirmation_timeout_s
        while True:
            sequence = _onboard_intent_sequence(self.mission_state_provider(), service_name)
            if sequence > sequence_before:
                return {
                    "success": True,
                    "message": f"service response missing; onboard mission status shows intent seq={sequence}",
                    "service_name": service_name,
                    "value": value,
                    "sequence_id": sequence,
                    "lifecycle": "acknowledged_onboard",
                    "confirmed_by": "mission_status",
                }
            if self.clock() >= deadline:
                return None
            self.sleep(self.confirmation_poll_s)

    def _reject(self, request: CommandRequest, reason: str, code: ErrorCode) -> ActionStartResponse:
        self.event_log.record_command_decision(
            command_id=request.command_id,
            request_id=request.request_id,
            accepted=False,
            reason=reason,
            source=EventSource.RUNTIME,
            client_label=request.client_label,
            mutating=True,
        )
        return ActionStartResponse(
            request_id=request.request_id,
            command_id=request.command_id,
            accepted=False,
            started=False,
            message=reason,
            rejection=CommandRejection(
                code=code,
                message=reason,
                request_id=request.request_id,
                command_id=request.command_id,
                retryable=code != ErrorCode.FORBIDDEN,
            ),
        )


def _onboard_intent_sequence(mission: Any, service_name: str) -> int:
    for intent in getattr(mission, "intents", None) or []:
        if getattr(intent, "service_name", "") == service_name:
            try:
                return int(getattr(intent, "sequence_id", 0))
            except (TypeError, ValueError):  # silent: not a valid value; the fallback stands in
                return 0
    return 0


def register_mission_intent_command_handlers(
    registry: DispatchRegistry,
    *,
    mission_state_provider: Callable[[], Any],
    service: MissionIntentServiceAdapter,
    event_log: RuntimeEventLog,
) -> MissionIntentCommandHandlers:
    handlers = MissionIntentCommandHandlers(
        mission_state_provider=mission_state_provider,
        service=service,
        event_log=event_log,
    )
    handlers.register(registry)
    return handlers

"""Payload, charger, and gripper runtime handlers.

The gripper (the magnetic charger gripper) as the Runtime API reports it:

- ``gripper_status`` is only ever what the board reports
  (``/payload/charger_gripper/gripper_status``, about once a second): a frame
  older than ``GRIPPER_STATUS_MAX_AGE_S`` (2.5 s, ``api.cable_hold``) is
  ``unknown``, and the payload domain's freshness follows that age (stale,
  never fresh forever);
- the node's commanded state (``/payload/charger_gripper/gripper_commanded``,
  ``GripperCommandState``): Close arms the gripper, which keeps reporting
  OPEN until a conducting cable enters and latches it. ``gripper_state``
  combines both: ``open``, ``armed`` (Close commanded, board OPEN),
  ``closed`` (board CLOSED), ``opening`` (Open commanded, board still
  CLOSED) or ``unknown`` (no fresh board frame);
- ``cable_hold_reason`` is the read-only evidence that the aircraft may hang
  on the cable (``api.cable_hold``); it refuses nothing;
- Open is refused here before the node is asked (``gripper_open_precheck``,
  the node's own rule as defence in depth) unless the board reports OPEN in a
  fresh frame or PX4's fresh state shows the aircraft armed and in the air.
  The node refuses with ``GRIPPER_COMMAND_RESPONSE_REFUSED`` and a message;
  both reach the operator. Close is never refused by that check. The bench
  open (``/payload/charger_gripper/bench_open``) is the CLI's alone and is
  never called from here;
- the operator override (``GripperCommandParameters.operator_override``, set
  only by the GC frontend's Open and Close): the command goes to the node
  whatever the mission or custom operation state and without the Open check,
  with the service's ``operator_override`` set, so the node skips its OPEN
  gate too and keeps an overridden OPEN until a CLOSE. Only the profile's
  payload restriction still applies (no board to reach). The decision is
  recorded in the event log with what it overrode. ``/cli/commands`` refuses
  the override (``override_refusal``): it is the GUI's alone.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
import math
from typing import Any, Callable, Protocol

from pydantic import ValidationError

from iii_drone_contracts import (
    ActionStartResponse,
    CommandId,
    CommandRejection,
    CommandRequest,
    ErrorCode,
    EventSource,
    GripperCommandParameters,
    HandlerPermission,
    PayloadDomainState,
)
from iii_drone_contracts.envelopes import Freshness, SourceAvailability

from .cable_hold import (
    GRIPPER_STATUS_MAX_AGE_S,
    CableHoldInputs,
    gripper_closed,
    gripper_known_open,
    gripper_status_label,
)
from .dispatch import DispatchRegistry
from .events import RuntimeEventLog
from ..ros_sampling import create_sampled_subscription
from ..ros_services import (
    ONBOARD_SERVICE_RESPONSE_TIMEOUT_SECONDS,
    create_reentrant_client,
    wait_for_service_response,
)


GRIPPER_COMMAND_SERVICE = "/payload/charger_gripper/gripper_command"
GRIPPER_STATUS_TOPIC = "/payload/charger_gripper/gripper_status"
GRIPPER_COMMANDED_TOPIC = "/payload/charger_gripper/gripper_commanded"
# The board publishes its status about once a second; a gripper status this
# old is unknown and the payload domain stale, rather than fresh forever.
PAYLOAD_STATUS_STALE_AFTER_SECONDS = GRIPPER_STATUS_MAX_AGE_S

# GripperCommandState.command
GRIPPER_COMMAND_UNKNOWN = 0
GRIPPER_COMMAND_OPEN = 1
GRIPPER_COMMAND_CLOSE = 2
# GripperCommand.Response.gripper_command_response
GRIPPER_RESPONSE_SUCCESS = 0
GRIPPER_RESPONSE_INVALID_COMMAND = 1
GRIPPER_RESPONSE_ERROR = 2
GRIPPER_RESPONSE_TIMEOUT = 3
GRIPPER_RESPONSE_REFUSED = 4

GRIPPER_STATE_LABELS = {
    "open": "Open",
    "armed": "Armed (waiting for cable)",
    "closed": "Closed (latched)",
    "opening": "Opening (board still reports CLOSED)",
    "unknown": "Unknown",
}
BENCH_HINT = "on the bench: iii payload gripper open --bench"
GRIPPER_COMMAND_IDS = frozenset({CommandId.PAYLOAD_GRIPPER_OPEN.value, CommandId.PAYLOAD_GRIPPER_CLOSE.value})


def _utc_now() -> datetime:
    return datetime.now(timezone.utc)


class GripperServiceAdapter(Protocol):
    def command(self, command: str, *, operator_override: bool = False) -> dict[str, Any]:
        ...


class UnavailableGripperServiceAdapter:
    def command(self, command: str, *, operator_override: bool = False) -> dict[str, Any]:
        del command, operator_override
        raise RuntimeError(f"gripper service unavailable: {GRIPPER_COMMAND_SERVICE}")


def override_refusal(request: CommandRequest) -> str | None:
    """Why ``/cli/commands`` refuses this request: the operator override is
    the GC frontend's alone (it posts ``/commands/actions/start``)."""
    if request.command_id not in GRIPPER_COMMAND_IDS:
        return None
    if (request.parameters or {}).get("operator_override") is True:
        return ("the gripper's operator override is the GUI's alone (GC frontend); the CLI opens and closes "
                "the gripper through the charger/gripper node's gate (iii payload gripper)")
    return None


def gripper_state(board: str, commanded: str) -> str:
    """The gripper's state from the board status (``open``/``closed``/
    ``unknown``, fresh only) and the commanded state (fresh only)."""
    if board == "closed":
        return "opening" if commanded == "open" else "closed"
    if board == "open":
        return "armed" if commanded == "close" else "open"
    return "unknown"


def _armed_in_flight(vehicle: Any) -> bool:
    return bool(
        vehicle is not None
        and getattr(vehicle, "known", False)
        and getattr(vehicle, "fresh", False)
        and not getattr(vehicle, "degraded", False)
        and getattr(vehicle, "armed", None) is True
        and getattr(vehicle, "in_air", None) is True
    )


def gripper_open_precheck(inputs: CableHoldInputs, vehicle: Any) -> str | None:
    """Why the Runtime API refuses Open now, or None.

    The node's own rule, checked first: Open goes ahead only while the board
    reports OPEN in a fresh frame, or while PX4's fresh state (``safety.
    VehicleSafetyState``) shows the aircraft armed and in the air. The node
    additionally demands upward thrust.
    """
    if gripper_known_open(inputs) or _armed_in_flight(vehicle):
        return None
    if gripper_closed(inputs):
        gripper = "the gripper reports CLOSED"
    else:
        age = inputs.gripper_status_age_s
        if inputs.gripper_status is None or age is None or not math.isfinite(float(age)):
            gripper = "the gripper's board status is unknown (no status frame)"
        else:
            gripper = f"the gripper's board status is unknown (last frame {float(age):.1f} s ago)"
    if vehicle is None or not getattr(vehicle, "known", False) or not getattr(vehicle, "fresh", False):
        detail = getattr(vehicle, "reason", None) or "vehicle state unknown"
        aircraft = f"the aircraft is not known to be armed in flight ({detail})"
    elif getattr(vehicle, "degraded", False):
        aircraft = f"the aircraft is not known to be armed in flight ({getattr(vehicle, 'reason', None) or 'vehicle state degraded'})"
    else:
        aircraft = "the aircraft is not armed in flight"
    return (f"Open refused: {gripper} and {aircraft}. The gripper opens only in flight with upward thrust "
            f"({BENCH_HINT}).")


class RosGripperServiceAdapter:
    def __init__(self, *, node_provider: Callable[[], Any | None], service_name: str = GRIPPER_COMMAND_SERVICE):
        self.node_provider = node_provider
        self.service_name = service_name
        self._client = None
        self._client_node = None

    def command(self, command: str, *, operator_override: bool = False) -> dict[str, Any]:
        from magnetic_charger_gripper_interfaces.srv import GripperCommand
        node = self.node_provider()
        if node is None:
            raise RuntimeError("runtime ROS node is not available for gripper commands")
        if node is not self._client_node:
            self._client = None
            self._client_node = node
        if self._client is None:
            self._client = create_reentrant_client(node, GripperCommand, self.service_name)
        if not self._client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f"gripper service unavailable: {self.service_name}")
        request = GripperCommand.Request()
        request.gripper_command = (
            GripperCommand.Request.GRIPPER_COMMAND_OPEN
            if command == "open"
            else GripperCommand.Request.GRIPPER_COMMAND_CLOSE
        )
        if operator_override:
            # The node skips its OPEN gate and logs what it overrode.
            request.operator_override = True
        response = wait_for_service_response(
            self._client,
            request,
            timeout_sec=ONBOARD_SERVICE_RESPONSE_TIMEOUT_SECONDS,
            label="gripper command response",
        )
        success = response.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS
        return {
            "success": bool(success),
            "response_code": int(response.gripper_command_response),
            # Why the node refused or failed (empty on success; absent before
            # the interface carried it).
            "message": str(getattr(response, "message", "") or ""),
            "service_name": self.service_name,
        }


@dataclass(frozen=True)
class PayloadPermission:
    allowed: bool
    reasons: list[str]


class PayloadPermissionGate:
    def __init__(
        self,
        *,
        mission_state_provider: Callable[[], Any],
        operation_state_provider: Callable[[], Any],
        profile_restriction: str | None = None,
    ):
        self.mission_state_provider = mission_state_provider
        self.operation_state_provider = operation_state_provider
        # Set when the runtime profile has no payload at all.
        self.profile_restriction = profile_restriction

    def operator_override_permission(self) -> PayloadPermission:
        """The operator override meets only the profile's payload restriction
        (a profile without payload has no board to reach)."""
        if self.profile_restriction:
            return PayloadPermission(allowed=False, reasons=[self.profile_restriction])
        return PayloadPermission(allowed=True, reasons=[])

    def gripper_permission(self) -> PayloadPermission:
        if self.profile_restriction:
            return PayloadPermission(allowed=False, reasons=[self.profile_restriction])
        reasons: list[str] = []
        mission = self.mission_state_provider()
        operation = self.operation_state_provider()
        if mission.latest.get("mission_active") is True or mission.mission_state == "active":
            reasons.append("gripper commands are disabled in Mission mode")
        if operation.latest.get("operation_active") is True or operation.active_operation_id:
            reasons.append("gripper commands are disabled while a custom operation action is active")
        return PayloadPermission(allowed=not reasons, reasons=reasons)


class PayloadStatusCache:
    def __init__(
        self,
        *,
        stale_after_seconds: float = PAYLOAD_STATUS_STALE_AFTER_SECONDS,
        clock: Callable[[], datetime] = _utc_now,
    ):
        self._stale_after = timedelta(seconds=stale_after_seconds)
        self._clock = clock
        self._battery_voltage: float | None = None
        self._charging_power: float | None = None
        self._charger_operating_mode: int | None = None
        self._charger_status: int | None = None
        self._gripper_status: int | None = None
        self._gripper_status_at: datetime | None = None
        self._gripper_commanded: int | None = None
        self._gripper_commanded_at: datetime | None = None
        self._gripper_last_refusal_reason: str | None = None
        self._last_update_at: datetime | None = None
        # Set by the API: the read-only cable hold (api.cable_hold).
        self.cable_hold_provider: Callable[[], str | None] | None = None

    def subscribe(self, node: Any) -> list[Any]:
        # 50 Hz state topics; the cache only needs the newest value.
        try:
            from std_msgs.msg import Float32
            from magnetic_charger_gripper_interfaces.msg import ChargerOperatingMode, ChargerStatus, GripperStatus
        except Exception:  # silent: not installed in this environment; the fallback stands in
            return []
        return [
            create_sampled_subscription(node, Float32, "/payload/charger_gripper/battery_voltage", self.handle_battery_voltage, 10),
            create_sampled_subscription(node, Float32, "/payload/charger_gripper/charging_power", self.handle_charging_power, 10),
            create_sampled_subscription(node, ChargerOperatingMode, "/payload/charger_gripper/charger_operating_mode", self.handle_charger_operating_mode, 10),
            create_sampled_subscription(node, ChargerStatus, "/payload/charger_gripper/charger_status", self.handle_charger_status, 10),
            create_sampled_subscription(node, GripperStatus, GRIPPER_STATUS_TOPIC, self.handle_gripper_status, 10),
            *self._subscribe_commanded(node),
        ]

    def _subscribe_commanded(self, node: Any) -> list[Any]:
        # Latched by the node (reliable, transient local, depth 1).
        try:
            from magnetic_charger_gripper_interfaces.msg import GripperCommandState
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        except Exception:  # silent: not installed in this environment; the fallback stands in
            return []
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        return [create_sampled_subscription(node, GripperCommandState, GRIPPER_COMMANDED_TOPIC, self.handle_gripper_commanded, qos)]

    def handle_battery_voltage(self, message: Any) -> None:
        self._battery_voltage = float(getattr(message, "data"))
        self._last_update_at = self._clock()

    def handle_charging_power(self, message: Any) -> None:
        self._charging_power = float(getattr(message, "data"))
        self._last_update_at = self._clock()

    def handle_charger_operating_mode(self, message: Any) -> None:
        self._charger_operating_mode = int(getattr(message, "operating_mode"))
        self._last_update_at = self._clock()

    def handle_charger_status(self, message: Any) -> None:
        self._charger_status = int(getattr(message, "charger_status"))
        self._last_update_at = self._clock()

    def handle_gripper_status(self, message: Any) -> None:
        self._gripper_status = int(getattr(message, "gripper_status"))
        self._gripper_status_at = self._last_update_at = self._clock()

    def handle_gripper_commanded(self, message: Any) -> None:
        self._gripper_commanded = int(getattr(message, "command"))
        reason = str(getattr(message, "last_refusal_reason", "") or "").strip()
        self._gripper_last_refusal_reason = reason or None
        self._gripper_commanded_at = self._clock()

    def _age(self, received: datetime | None) -> float | None:
        if received is None:
            return None
        return max(0.0, (self._clock() - received).total_seconds())

    def gripper_reading(self) -> tuple[int | None, float | None]:
        """The board's last gripper status and its age in seconds (the cable
        hold judges its freshness)."""
        return self._gripper_status, self._age(self._gripper_status_at)

    def gripper_inputs(self) -> CableHoldInputs:
        status, age = self.gripper_reading()
        return CableHoldInputs(gripper_status=status, gripper_status_age_s=age)

    def _commanded(self) -> tuple[str, float | None]:
        label = {GRIPPER_COMMAND_OPEN: "open", GRIPPER_COMMAND_CLOSE: "close"}.get(
            self._gripper_commanded if self._gripper_commanded is not None else GRIPPER_COMMAND_UNKNOWN, "unknown"
        )
        return label, self._age(self._gripper_commanded_at)

    @staticmethod
    def _provided(provider: Callable[[], str | None] | None) -> str | None:
        if provider is None:
            return None
        try:
            return provider()
        except Exception as exc:  # never fail the payload state
            return f"could not be evaluated: {exc}"

    def state(self, *, permission: PayloadPermission | None = None) -> PayloadDomainState:
        inputs = self.gripper_inputs()
        board = gripper_status_label(inputs)
        age = inputs.gripper_status_age_s
        commanded, commanded_age = self._commanded()
        fresh_command = commanded if commanded_age is not None and commanded_age <= GRIPPER_STATUS_MAX_AGE_S else "unknown"
        state = gripper_state(board, fresh_command)
        latest = {
            "battery_voltage": self._battery_voltage,
            "charging_power": self._charging_power,
            "charger_operating_mode": self._charger_operating_mode,
            "charger_operating_mode_label": self._operating_mode_label(self._charger_operating_mode),
            "charger_status": self._charger_status,
            "charger_status_label": self._charger_status_label(self._charger_status),
            # Only a fresh board frame: an older one is unknown (None).
            "gripper_status": self._gripper_status if board != "unknown" else None,
            "gripper_status_label": board,
            "gripper_status_age_s": None if age is None else round(age, 2),
            "gripper_commanded": commanded,
            "gripper_commanded_age_s": None if commanded_age is None else round(commanded_age, 2),
            "gripper_state": state,
            "gripper_state_label": GRIPPER_STATE_LABELS[state],
            "gripper_last_refusal_reason": self._gripper_last_refusal_reason,
            "cable_hold_reason": self._provided(self.cable_hold_provider),
            "permissions": {
                "gripper_commands_allowed": permission.allowed if permission else None,
                "gripper_command_rejections": permission.reasons if permission else [],
            },
        }
        freshness, degraded_reason = self._freshness(age)
        return PayloadDomainState(
            source_label="payload_status",
            source_timestamp=self._last_update_at,
            freshness=freshness,
            source_availability=SourceAvailability.AVAILABLE if self._last_update_at else SourceAvailability.UNAVAILABLE,
            degraded_reason=degraded_reason,
            latest=latest,
            gripper_status=latest["gripper_status_label"],
            charger_status=latest["charger_status_label"],
            battery_voltage=self._battery_voltage,
            charging_power=self._charging_power,
        )

    def _freshness(self, gripper_age: float | None) -> tuple[Freshness, str | None]:
        """The gripper status age decides: the board sends it with the rest."""
        if self._last_update_at is None:
            return Freshness.UNKNOWN, "payload status topics have not been received"
        if gripper_age is None:
            return Freshness.UNKNOWN, "the gripper status has not been received"
        if gripper_age > self._stale_after.total_seconds():
            return Freshness.STALE, (
                f"the gripper status is {gripper_age:.1f} s old (the board reports about once a second); "
                "the gripper is unknown"
            )
        return Freshness.FRESH, None

    def _charger_status_label(self, value: int | None) -> str:
        if value == 0:
            return "disabled"
        if value == 1:
            return "charging"
        if value == 2:
            return "fully_charged"
        return "unknown"

    def _operating_mode_label(self, value: int | None) -> str:
        if value == 0:
            return "open"
        if value is None:
            return "unknown"
        return f"mode_{value}"


class PayloadCommandHandlers:
    def __init__(
        self,
        *,
        status_cache: PayloadStatusCache,
        permission_gate: PayloadPermissionGate,
        gripper_service: GripperServiceAdapter,
        event_log: RuntimeEventLog,
        open_precheck: Callable[[], str | None] | None = None,
    ):
        self.status_cache = status_cache
        self.permission_gate = permission_gate
        self.gripper_service = gripper_service
        self.event_log = event_log
        # Why Open is refused before the node is asked (gripper_open_precheck).
        self.open_precheck = open_precheck

    def register(self, registry: DispatchRegistry) -> None:
        registry.register_action(
            CommandId.PAYLOAD_GRIPPER_OPEN.value,
            self.handle,
            permission=HandlerPermission.MUTATING,
            transport="ros_service",
            summary="Open payload gripper",
        )
        registry.register_action(
            CommandId.PAYLOAD_GRIPPER_CLOSE.value,
            self.handle,
            permission=HandlerPermission.MUTATING,
            transport="ros_service",
            summary="Close payload gripper",
        )

    def handle(self, request: CommandRequest) -> ActionStartResponse:
        command = "open" if request.command_id == CommandId.PAYLOAD_GRIPPER_OPEN.value else "close"
        try:
            parameters = GripperCommandParameters.model_validate(getattr(request, "parameters", None) or {})
        except ValidationError as exc:
            problems = "; ".join(
                f"{'.'.join(str(part) for part in error.get('loc', ())) or 'parameters'}: {error.get('msg')}"
                for error in exc.errors()
            )
            return self._reject(request, f"invalid gripper command parameters: {problems}", ErrorCode.INVALID_REQUEST)
        if parameters.operator_override:
            return self._operator_override(request, command)
        permission = self.permission_gate.gripper_permission()
        if not permission.allowed:
            return self._reject(request, "; ".join(permission.reasons), ErrorCode.FORBIDDEN)
        if command == "open" and self.open_precheck is not None:
            refusal = self._open_refusal()
            if refusal is not None:
                return self._reject(request, refusal, ErrorCode.FORBIDDEN)
        try:
            result = self.gripper_service.command(command, operator_override=False)
        except Exception as exc:
            return self._reject(request, str(exc), ErrorCode.HANDLER_UNAVAILABLE)
        if not result.get("success", False):
            reason, code = _node_failure(command, result)
            return self._reject(request, reason, code, gripper=result)
        return self._accepted(request, result, permission)

    def _open_refusal(self) -> str | None:
        try:
            return self.open_precheck() if self.open_precheck is not None else None
        except Exception as exc:  # a check that cannot run refuses
            return f"Open refused: the open check failed ({exc})"

    def _operator_override(self, request: CommandRequest, command: str) -> ActionStartResponse:
        """The GUI's Open or Close: past the mission rule and the Open check,
        and the node skips its OPEN gate (operator_override)."""
        permission = self.permission_gate.operator_override_permission()
        if not permission.allowed:
            return self._reject(request, "; ".join(permission.reasons), ErrorCode.FORBIDDEN)
        overridden = list(self.permission_gate.gripper_permission().reasons)
        if command == "open":
            refusal = self._open_refusal()
            if refusal is not None:
                overridden.append(refusal)
        try:
            result = self.gripper_service.command(command, operator_override=True)
        except Exception as exc:
            return self._reject(request, str(exc), ErrorCode.HANDLER_UNAVAILABLE)
        if not result.get("success", False):
            reason, code = _node_failure(command, result)
            return self._reject(request, reason, code, gripper=result)
        self.event_log.record_command_decision(
            command_id=request.command_id,
            request_id=request.request_id,
            accepted=True,
            reason="operator override (GUI)" + (f"; overrode: {'; '.join(overridden)}" if overridden else ""),
            source=EventSource.RUNTIME,
            client_label=request.client_label,
            mutating=True,
            details={"operator_override": True, "overridden": overridden},
        )
        return self._accepted(request, result, self.permission_gate.gripper_permission())

    def _accepted(
        self, request: CommandRequest, result: dict[str, Any], permission: PayloadPermission
    ) -> ActionStartResponse:
        # The gripper status is only ever what the board reports. A successful
        # Close only arms the magnetic gripper (it latches when a conducting
        # cable enters), so the command result says nothing about the state.
        message = str(result.get("message") or "").strip() or None
        return ActionStartResponse(
            request_id=request.request_id,
            command_id=request.command_id,
            accepted=True,
            started=False,
            message=message,
            result={"gripper": result, "payload": self.status_cache.state(permission=permission).model_dump(mode="json")},
        )

    def _reject(
        self, request: CommandRequest, reason: str, code: ErrorCode, *, gripper: dict[str, Any] | None = None
    ) -> ActionStartResponse:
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
            result={
                **({"gripper": gripper} if gripper is not None else {}),
                "payload": self.status_cache.state(permission=self.permission_gate.gripper_permission()).model_dump(mode="json"),
            },
        )


def _node_failure(command: str, result: dict[str, Any]) -> tuple[str, ErrorCode]:
    """The node's refusal or failure as the operator's message and code."""
    code = result.get("response_code")
    message = str(result.get("message") or "").strip()
    verb = "Open" if command == "open" else "Close"
    if code == GRIPPER_RESPONSE_REFUSED:
        return (f"{verb} refused by the gripper node: {message or 'no reason given'}", ErrorCode.FORBIDDEN)
    if code == GRIPPER_RESPONSE_ERROR:
        return (f"{verb} failed: the gripper node reported an error: {message or 'no detail given'}",
                ErrorCode.HANDLER_UNAVAILABLE)
    if code == GRIPPER_RESPONSE_TIMEOUT:
        return (f"{verb} failed: the gripper board did not answer in time" + (f": {message}" if message else ""),
                ErrorCode.HANDLER_UNAVAILABLE)
    if code == GRIPPER_RESPONSE_INVALID_COMMAND:
        return (f"{verb} failed: the gripper node rejected the command as invalid" + (f": {message}" if message else ""),
                ErrorCode.INVALID_REQUEST)
    return (f"{verb} failed: the gripper node did not report success" + (f": {message}" if message else ""),
            ErrorCode.HANDLER_UNAVAILABLE)


def register_payload_command_handlers(
    registry: DispatchRegistry,
    *,
    status_cache: PayloadStatusCache,
    permission_gate: PayloadPermissionGate,
    gripper_service: GripperServiceAdapter,
    event_log: RuntimeEventLog,
    open_precheck: Callable[[], str | None] | None = None,
) -> PayloadCommandHandlers:
    handlers = PayloadCommandHandlers(
        status_cache=status_cache,
        permission_gate=permission_gate,
        gripper_service=gripper_service,
        event_log=event_log,
        open_precheck=open_precheck,
    )
    handlers.register(registry)
    return handlers

"""Body-alignment calibration of the OptiTrack pose relay (opti_track profile).

A Motive rigid body takes the world axes at the moment it is created, so its
axes need not be the flight controller's, and PX4 then takes a wrong heading
from the motion capture. The pose relay measures the fixed rotation between
the two while the operator moves the aircraft by hand: it compares the
rotations OptiTrack sees with those the flight controller's gyro integrates.

The runtime starts and cancels a relay session (``opti_track.calibration.start``
and ``.cancel``), follows the relay's latched status topic for the GUI and the
CLI, and persists a successful result to the profile's parameters
(``/opti_track/pose_relay/body_alignment_{roll,pitch,yaw}_deg``) through the
configuration server. The relay applies the result at once; the persisted
values are what it reads on its next start.

Arming is held at III's arming authority from the accepted start until the
result is persisted, or the session fails or is cancelled (an operation hold,
``runtime_api/opti_track_calibration/<n>``, ending at
``CALIBRATION_HOLD_TIMEOUT_S`` at the latest; arming audit C5). The aircraft
is moved by hand meanwhile. A start is refused, before the relay is asked,
when the authority is unreachable, and while PX4 reports the aircraft armed or
in the air or the vehicle state is not known (the mutation gate).
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import math
import threading
from typing import Any, Callable, Protocol

from iii_drone_contracts import (
    ActionStartResponse,
    CommandId,
    CommandRejection,
    CommandRequest,
    ConfigurationApplyRequest,
    ErrorCode,
    EventSource,
    HandlerPermission,
    OptiTrackCalibrationState,
    ParameterEdit,
)
from iii_drone_contracts.envelopes import Freshness

from .dispatch import DispatchRegistry
from .events import RuntimeEventLog
from ..ros_sampling import create_sampled_subscription
from ..ros_services import (
    ONBOARD_SERVICE_RESPONSE_TIMEOUT_SECONDS,
    create_reentrant_client,
    wait_for_service_response,
)

# The calibration exists only where PX4 positions from the motion-capture relay.
CALIBRATION_PROFILES = frozenset({"opti_track"})
CALIBRATION_STATUS_TOPIC = "/opti_track/pose_relay/calibration"
CALIBRATION_START_SERVICE = "/opti_track/pose_relay/calibration/start"
CALIBRATION_CANCEL_SERVICE = "/opti_track/pose_relay/calibration/cancel"
ALIGNMENT_PARAMETERS = {
    "roll": "body_alignment_roll_deg",
    "pitch": "body_alignment_pitch_deg",
    "yaw": "body_alignment_yaw_deg",
}
# The relay publishes once a second while collecting.
SAMPLE_RATE_HZ = 2.0
# The calibration's arming hold: the hand-moved collection and the persist.
CALIBRATION_HOLD_NAME = "opti_track_calibration"
CALIBRATION_HOLD_REASON = "OptiTrack body-alignment calibration running"
CALIBRATION_HOLD_TIMEOUT_S = 300.0
_HOLD_ENDING_STATES = {"idle", "failed", "cancelled"}
COLLECTING_STALE_AFTER_SECONDS = 3.0

_STATES = {"idle", "collecting", "succeeded", "failed", "cancelled"}
_FLOAT_FIELDS = (
    "progress",
    "elapsed_s",
    "timeout_s",
    "rotation_deg",
    "axis_spread",
    "residual_deg",
    "uncertainty_deg",
    "lag_ms",
    "estimate_roll_deg",
    "estimate_pitch_deg",
    "estimate_yaw_deg",
    "result_roll_deg",
    "result_pitch_deg",
    "result_yaw_deg",
    "applied_roll_deg",
    "applied_pitch_deg",
    "applied_yaw_deg",
)


def _utc_now() -> datetime:
    return datetime.now(timezone.utc)


def _number(value: str | None) -> float | None:
    try:
        number = float(value) if value is not None else None
    except ValueError:  # silent: not a valid value; the fallback stands in
        return None
    return number if number is not None and math.isfinite(number) else None


class AlignmentPersister(Protocol):
    def persist(self, roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[bool, str]:
        ...


class ConfigurationAlignmentPersister:
    """Writes the alignment to the active parameter set through the configuration server.

    The parameters are boot-only: the server persists them and marks them
    pending for the relay's next start (it applied the result already).
    """

    def __init__(self, *, controller_provider: Callable[[], Any]):
        self.controller_provider = controller_provider

    def persist(self, roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[bool, str]:
        controller = self.controller_provider()
        manifest = controller.manifest()
        targets: dict[str, tuple[str, str]] = {}
        for node in manifest.nodes:
            for group in node.groups:
                for parameter in group.parameters:
                    for axis, suffix in ALIGNMENT_PARAMETERS.items():
                        if parameter.name.rstrip("/").endswith(suffix):
                            targets[axis] = (parameter.node_id, parameter.name)
        missing = [axis for axis in ALIGNMENT_PARAMETERS if axis not in targets]
        if missing:
            return False, (
                "the configuration server does not list the body-alignment parameters ("
                + ", ".join(missing) + "); deploy the configuration with iii deploy dev --build"
            )
        values = {"roll": roll_deg, "pitch": pitch_deg, "yaw": yaw_deg}
        response = controller.apply(
            ConfigurationApplyRequest(
                edits=[
                    ParameterEdit(node_id=targets[axis][0], name=targets[axis][1], value=round(float(values[axis]), 3))
                    for axis in ("roll", "pitch", "yaw")
                ],
                operator_id="opti-track-calibration",
            )
        )
        if not response.ok:
            reasons = sorted({result.message for result in response.results if result.message})
            return False, "the alignment was not saved: " + ("; ".join(reasons) or "configuration apply failed")
        return True, "saved to the opti_track parameters; the relay reads it on its next start"


class OptiTrackCalibrationMonitor:
    """The relay's newest calibration status, and the persisting of a successful one."""

    def __init__(
        self,
        *,
        enabled: bool,
        persister: AlignmentPersister | None = None,
        event_log: RuntimeEventLog | None = None,
        run_in_background: Callable[[Callable[[], None]], None] | None = None,
    ):
        self.enabled = enabled
        self.persister = persister
        self.event_log = event_log
        self.run_in_background = run_in_background or (
            lambda work: threading.Thread(target=work, name="opti-track-calibration-persist", daemon=True).start()
        )
        self._lock = threading.Lock()
        self._status: dict[str, Any] | None = None
        self._status_at: datetime | None = None
        self._persisted: dict[str, tuple[bool | None, str]] = {}
        # The arming hold of the running session: (owner, release), ended
        # when the session fails, is cancelled or its result is persisted.
        self._hold: tuple[str, Callable[[str], Any]] | None = None

    def hold_until_done(self, owner: str, release: Callable[[str], Any]) -> None:
        """Keep this arming hold until the started session ends (persisted, failed or cancelled)."""
        with self._lock:
            previous, self._hold = self._hold, (owner, release)
        if previous is not None:
            previous[1](previous[0])

    def end_hold(self) -> None:
        with self._lock:
            hold, self._hold = self._hold, None
        if hold is not None:
            try:
                hold[1](hold[0])
            except Exception:  # noqa: BLE001 - the hold ends at its timeout anyway
                pass  # silent: a status read never fails; the fallback stands in

    def subscribe(self, node: Any) -> list[Any]:
        if not self.enabled:
            return []
        try:
            from diagnostic_msgs.msg import DiagnosticStatus
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        except Exception:  # silent: not installed in this environment; the fallback stands in
            return []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        return [
            create_sampled_subscription(
                node,
                DiagnosticStatus,
                CALIBRATION_STATUS_TOPIC,
                self.handle_status_message,
                qos,
                rate_hz=SAMPLE_RATE_HZ,
            )
        ]

    def handle_status_message(self, message: Any) -> None:
        values = {str(item.key): str(item.value) for item in getattr(message, "values", [])}
        status: dict[str, Any] = {
            "state": values.get("state") if values.get("state") in _STATES else "unknown",
            "session_id": values.get("session_id") or None,
            "message": str(getattr(message, "message", "")) or None,
            "hint": values.get("hint") or None,
            "windows": int(values["windows"]) if values.get("windows", "").isdigit() else None,
        }
        for field in _FLOAT_FIELDS:
            status[field] = _number(values.get(field))
        persist = False
        with self._lock:
            self._status = status
            self._status_at = _utc_now()
            session = status["session_id"]
            if status["state"] == "succeeded" and session and session not in self._persisted:
                self._persisted[session] = (None, "saving the alignment to the opti_track parameters")
                persist = True
        if persist:
            self.run_in_background(lambda: self._persist(status))
        elif status["state"] in _HOLD_ENDING_STATES:
            self.end_hold()

    def _persist(self, status: dict[str, Any]) -> None:
        session = status["session_id"]
        if self.persister is None:
            outcome = (False, "no configuration server is available to save the alignment")
        else:
            try:
                outcome = self.persister.persist(
                    status.get("result_roll_deg") or 0.0,
                    status.get("result_pitch_deg") or 0.0,
                    status.get("result_yaw_deg") or 0.0,
                )
            except Exception as exc:  # noqa: BLE001 - reported to the operator
                outcome = (False, f"the alignment was not saved: {exc}")
        with self._lock:
            self._persisted[session] = outcome
        # Persisted (or not): the hand-moved session is over.
        self.end_hold()
        if self.event_log is not None:
            self.event_log.record_command_decision(
                command_id=CommandId.OPTI_TRACK_CALIBRATION_START.value,
                request_id=session,
                accepted=outcome[0],
                reason=outcome[1],
                source=EventSource.RUNTIME,
                client_label="opti-track-calibration",
                mutating=True,
                details={
                    "roll_deg": status.get("result_roll_deg"),
                    "pitch_deg": status.get("result_pitch_deg"),
                    "yaw_deg": status.get("result_yaw_deg"),
                },
            )

    def state(self, now: datetime | None = None) -> OptiTrackCalibrationState | None:
        if not self.enabled:
            return None
        now = now or _utc_now()
        with self._lock:
            status = dict(self._status) if self._status else None
            status_at = self._status_at
            persisted = self._persisted.get(status["session_id"]) if status and status.get("session_id") else None
        if status is None:
            return OptiTrackCalibrationState(
                state="unknown",
                message="no calibration status from the pose relay",
                freshness=Freshness.UNKNOWN,
            )
        freshness = Freshness.FRESH
        if status["state"] == "collecting" and status_at is not None:
            if (now - status_at).total_seconds() > COLLECTING_STALE_AFTER_SECONDS:
                freshness = Freshness.STALE
        return OptiTrackCalibrationState(
            **status,
            freshness=freshness,
            timestamp=status_at,
            persisted=persisted[0] if persisted else None,
            persist_message=persisted[1] if persisted else None,
        )


class CalibrationServiceAdapter(Protocol):
    def call(self, service: str) -> tuple[bool, str]:
        ...


class RosCalibrationServiceAdapter:
    """std_srvs/Trigger calls to the pose relay."""

    def __init__(self, *, node_provider: Callable[[], Any | None]):
        self.node_provider = node_provider
        self._clients: dict[str, Any] = {}
        self._client_node = None

    def call(self, service: str) -> tuple[bool, str]:
        from std_srvs.srv import Trigger

        node = self.node_provider()
        if node is None:
            raise RuntimeError("runtime ROS node is not available for the calibration")
        if self._client_node is not node:
            self._clients = {}
            self._client_node = node
        client = self._clients.get(service)
        if client is None:
            client = create_reentrant_client(node, Trigger, service)
            self._clients[service] = client
        if not client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f"the OptiTrack pose relay is not running ({service} unavailable)")
        response = wait_for_service_response(
            client,
            Trigger.Request(),
            timeout_sec=ONBOARD_SERVICE_RESPONSE_TIMEOUT_SECONDS,
            label=service,
        )
        return bool(response.success), str(response.message)


@dataclass
class OptiTrackCalibrationCommandHandlers:
    service: CalibrationServiceAdapter
    monitor: OptiTrackCalibrationMonitor
    event_log: RuntimeEventLog
    profile: str
    mutation_gate: Any | None = None
    arming_holds: Any | None = None

    def register(self, registry: DispatchRegistry) -> None:
        registry.register_action(
            CommandId.OPTI_TRACK_CALIBRATION_START.value,
            self.handle,
            permission=HandlerPermission.MUTATING,
            transport="ros_service",
            summary="Start the OptiTrack body-alignment calibration",
        )
        registry.register_action(
            CommandId.OPTI_TRACK_CALIBRATION_CANCEL.value,
            self.handle,
            permission=HandlerPermission.MUTATING,
            transport="ros_service",
            summary="Cancel the OptiTrack body-alignment calibration",
        )

    def handle(self, request: CommandRequest) -> ActionStartResponse:
        starting = request.command_id == CommandId.OPTI_TRACK_CALIBRATION_START.value
        if self.profile not in CALIBRATION_PROFILES:
            return self._reject(
                request,
                f"the OptiTrack body-alignment calibration exists only in the opti_track profile, not {self.profile}",
                ErrorCode.PROFILE_RESTRICTED,
            )
        if starting and self.mutation_gate is not None:
            reason = self.mutation_gate.rejection_reason(request.command_id)
            if reason is not None:
                return self._reject(request, reason, ErrorCode.FORBIDDEN)
        if starting and self.arming_holds is not None:
            unreachable = self.arming_holds.unreachable()
            if unreachable is not None:
                return self._reject(
                    request,
                    f"arming cannot be held during the calibration: {unreachable}; boot III and try again",
                    ErrorCode.CONFLICT,
                )
        service = CALIBRATION_START_SERVICE if starting else CALIBRATION_CANCEL_SERVICE
        try:
            success, message = self.service.call(service)
        except Exception as exc:  # noqa: BLE001 - the relay may be down
            return self._reject(request, str(exc), ErrorCode.HANDLER_UNAVAILABLE)
        if not success:
            return self._reject(request, message, ErrorCode.CONFLICT)
        if starting and self.arming_holds is not None:
            owner = self.arming_holds.acquire(
                CALIBRATION_HOLD_NAME, CALIBRATION_HOLD_REASON, CALIBRATION_HOLD_TIMEOUT_S
            )
            self.monitor.hold_until_done(owner, self.arming_holds.release_owner)
        elif not starting:
            self.monitor.end_hold()
        self.event_log.record_command_decision(
            command_id=request.command_id,
            request_id=request.request_id,
            accepted=True,
            reason=None,
            source=EventSource.RUNTIME,
            client_label=request.client_label,
            mutating=True,
            details={"relay": message},
        )
        state = self.monitor.state()
        return ActionStartResponse(
            request_id=request.request_id,
            command_id=request.command_id,
            accepted=True,
            started=False,
            message=message,
            result={
                "relay": message,
                "calibration": state.model_dump(mode="json") if state else None,
            },
        )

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
                retryable=code not in {ErrorCode.FORBIDDEN, ErrorCode.PROFILE_RESTRICTED},
            ),
        )


def register_opti_track_calibration_command_handlers(
    registry: DispatchRegistry,
    *,
    service: CalibrationServiceAdapter,
    monitor: OptiTrackCalibrationMonitor,
    event_log: RuntimeEventLog,
    profile: str,
    mutation_gate: Any | None = None,
    arming_holds: Any | None = None,
) -> OptiTrackCalibrationCommandHandlers:
    handlers = OptiTrackCalibrationCommandHandlers(
        service=service,
        monitor=monitor,
        event_log=event_log,
        profile=profile,
        mutation_gate=mutation_gate,
        arming_holds=arming_holds,
    )
    handlers.register(registry)
    return handlers

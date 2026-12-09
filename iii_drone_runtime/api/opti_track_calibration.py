"""Body-alignment calibration of the OptiTrack pose relay (opti_track profile).

A Motive rigid body takes the world axes at the moment it is created, so its
axes need not be the flight controller's, and PX4 then takes a wrong heading
from the motion capture. The pose relay measures the fixed rotation between
the two while the operator moves the aircraft by hand: it compares the
rotations OptiTrack sees with those the flight controller's gyro integrates.

The runtime starts and cancels a relay session (``opti_track.calibration.start``
and ``.cancel``) and follows the relay's latched status topic for the GUI and
the CLI. The calibration is not a managed parameter: the runtime saves a
successful result to the calibration file
(``iii_drone_runtime.opti_track_calibration_file``) and has the relay reload
it; the relay forwards poses to PX4 only with a valid calibration of its rigid
body from that file, so it starts forwarding as soon as the file is saved.

Arming is held at III's arming authority from the accepted start until the
result is saved, or the session fails or is cancelled (an operation hold,
``runtime_api/opti_track_calibration/<n>``, ending at
``CALIBRATION_HOLD_TIMEOUT_S`` at the latest; arming audit C5). The aircraft
is moved by hand meanwhile. A start is refused, before the relay is asked,
when the authority is unreachable, and while PX4 reports the aircraft armed or
in the air or the vehicle state is not known (the mutation gate).

``opti_track.calibration.import`` is the one-time migration of a calibration
from before the file existed: the alignment the
``/opti_track/pose_relay/body_alignment_*`` parameters of the ``opti_track``
living parameter set held (still in the set, or retired by the configuration's
reconciliation into a shadow). It runs only when asked, only while no
calibration file exists, and refuses a zero alignment (never calibrated).
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import threading
from typing import Any, Callable, Mapping, Protocol

import yaml

from iii_drone_contracts import (
    ActionStartResponse,
    CommandId,
    CommandRejection,
    CommandRequest,
    ErrorCode,
    EventSource,
    HandlerPermission,
    OptiTrackCalibrationState,
)
from iii_drone_contracts.envelopes import Freshness

from .configuration_living import LivingSetError, living_root, read_living_set
from .dispatch import DispatchRegistry
from .events import RuntimeEventLog
from ..opti_track_calibration_file import (
    CalibrationFileError,
    StoredCalibration,
    calibration_file_path,
    configured_rigid_body_id,
    write_calibration,
)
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
CALIBRATION_RELOAD_SERVICE = "/opti_track/pose_relay/calibration/reload"
# The retired managed parameters the legacy import reads.
LEGACY_SCOPE = "opti_track"
LEGACY_ALIGNMENT_PARAMETERS = {
    "roll": "/opti_track/pose_relay/body_alignment_roll_deg",
    "pitch": "/opti_track/pose_relay/body_alignment_pitch_deg",
    "yaw": "/opti_track/pose_relay/body_alignment_yaw_deg",
}
LEGACY_RIGID_BODY_PARAMETER = "/opti_track/pose_relay/rigid_body_id"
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
_TEXT_FIELDS = ("calibration_file", "calibration_message", "calibrated_at", "calibration_source")


def _utc_now() -> datetime:
    return datetime.now(timezone.utc)


def _number(value: str | None) -> float | None:
    try:
        number = float(value) if value is not None else None
    except ValueError:  # silent: not a valid value; the fallback stands in
        return None
    return number if number is not None and math.isfinite(number) else None


def _flag(value: str | None) -> bool | None:
    if value in {"true", "false"}:
        return value == "true"
    return None


def _integer(value: str | None) -> int | None:
    try:
        return int(value) if value is not None else None
    except ValueError:  # silent: not a number; None stands for it
        return None


def _iso_now(now: Callable[[], datetime]) -> str:
    return now().astimezone(timezone.utc).isoformat(timespec="seconds")


class AlignmentPersister(Protocol):
    def persist(self, status: dict[str, Any]) -> tuple[bool, str]:
        ...


class CalibrationServiceAdapter(Protocol):
    def call(self, service: str) -> tuple[bool, str]:
        ...


def _target(
    status: Mapping[str, Any] | None, environment: Mapping[str, str]
) -> tuple[Path, int] | str:
    """The calibration file and rigid body the relay reads, or why they are unknown.

    The runtime writes only the file the relay itself reports reading, and the
    relay's own rigid body: a different III_OPTI_TRACK_CALIBRATION_FILE,
    CONFIG_BASE_DIR or III_OPTI_TRACK_RIGID_BODY_ID of the two processes is
    refused, never guessed.
    """

    path = calibration_file_path(environment)
    status = status or {}
    reported_file = status.get("calibration_file")
    if not reported_file:
        return "the pose relay has not reported its calibration file (is it running?)"
    if Path(reported_file) != path:
        return (
            f"the pose relay reads {reported_file}, but the runtime would write {path}; give the system "
            "daemon and the Runtime API the same III_OPTI_TRACK_CALIBRATION_FILE and CONFIG_BASE_DIR"
        )
    rigid_body_id = status.get("rigid_body_id")
    if not isinstance(rigid_body_id, int) or rigid_body_id < 0:
        return "the pose relay has no rigid body configured (III_OPTI_TRACK_RIGID_BODY_ID)"
    configured = configured_rigid_body_id(environment)
    if configured is not None and configured != rigid_body_id:
        return (
            f"the pose relay runs rigid body {rigid_body_id}, but this host is provisioned for rigid body "
            f"{configured}; restart the system daemon after provisioning"
        )
    return path, rigid_body_id


class FileAlignmentPersister:
    """Saves a successful calibration to the relay's calibration file, then has the relay reload it.

    The relay forwards poses to PX4 only with the file's calibration, so it
    starts forwarding (bumping the odometry reset counter, so PX4 takes the new
    heading at once) as soon as the reload succeeds.
    """

    def __init__(
        self,
        *,
        service: CalibrationServiceAdapter | None,
        environment: Mapping[str, str] | None = None,
        now: Callable[[], datetime] | None = None,
    ):
        self.service = service
        self.environment = environment if environment is not None else os.environ
        self.now = now or _utc_now

    def persist(self, status: dict[str, Any]) -> tuple[bool, str]:
        target = _target(status, self.environment)
        if isinstance(target, str):
            return False, f"the calibration was not saved: {target}"
        path, rigid_body_id = target
        values = [status.get(f"result_{axis}_deg") for axis in ("roll", "pitch", "yaw")]
        if any(not isinstance(value, float) for value in values):
            return False, "the calibration was not saved: the relay's result is incomplete"
        calibration = StoredCalibration(
            rigid_body_id=rigid_body_id,
            roll_deg=values[0],
            pitch_deg=values[1],
            yaw_deg=values[2],
            source="calibration",
            calibrated_at=_iso_now(self.now),
            session_id=status.get("session_id"),
            residual_deg=status.get("residual_deg"),
            uncertainty_deg=status.get("uncertainty_deg"),
            delay_ms=status.get("lag_ms"),
        )
        try:
            write_calibration(path, calibration)
        except (CalibrationFileError, OSError) as exc:
            return False, f"the calibration was not saved to {path}: {exc}"
        return True, f"saved to {path}; " + _reload(self.service)


def _reload(service: CalibrationServiceAdapter | None) -> str:
    """Has the relay read the calibration file again; what it answered."""

    if service is None:
        return "the relay reads it on its next start"
    try:
        loaded, message = service.call(CALIBRATION_RELOAD_SERVICE)
    except Exception as exc:  # noqa: BLE001 - reported to the operator
        return f"the relay did not reload it ({exc}); it reads it on its next start"
    if loaded:
        return f"the relay is {message}" if message.startswith("forwarding") else message
    return f"the relay did not take it: {message}"


@dataclass(frozen=True)
class LegacyCalibration:
    """The body alignment the retired opti_track parameters held."""

    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    rigid_body_id: int | None
    # The living set or retired-value shadow it was read from.
    source: str

    def is_zero(self) -> bool:
        return self.roll_deg == 0.0 and self.pitch_deg == 0.0 and self.yaw_deg == 0.0


def _legacy_from_values(values: Mapping[str, Any], source: str) -> LegacyCalibration | None:
    angles = [values.get(name) for name in LEGACY_ALIGNMENT_PARAMETERS.values()]
    if any(isinstance(angle, bool) or not isinstance(angle, (int, float)) for angle in angles):
        return None
    if not all(math.isfinite(float(angle)) for angle in angles):
        return None
    rigid_body_id = values.get(LEGACY_RIGID_BODY_PARAMETER)
    return LegacyCalibration(
        roll_deg=float(angles[0]),
        pitch_deg=float(angles[1]),
        yaw_deg=float(angles[2]),
        rigid_body_id=rigid_body_id if isinstance(rigid_body_id, int) and not isinstance(rigid_body_id, bool)
        and rigid_body_id >= 0 else None,
        source=source,
    )


def find_legacy_calibration(environment: Mapping[str, str] | None = None) -> LegacyCalibration | None:
    """The opti_track living set's retired body alignment, or None.

    Before the new configuration contract is reconciled the active opti_track
    set still holds the ``/opti_track/pose_relay/*`` values. Reconciliation
    removes them from the set and keeps them in a shadow
    (``shadows/opti_track/<manifest>/<set>.json``); the newest shadow of the
    set that was active then is used.
    """

    environment = environment if environment is not None else os.environ
    try:
        living = read_living_set(LEGACY_SCOPE, environment=environment)
    except LivingSetError:
        living = None
    root = living_root(environment)
    if living is not None and living.exists and living.content:
        try:
            document = yaml.safe_load(living.content) or {}
            values = document.get("/**", {}).get("ros__parameters", {})
        except (yaml.YAMLError, AttributeError):
            values = {}
        found = _legacy_from_values(values if isinstance(values, dict) else {},
                                    str(root / "parameter_sets" / LEGACY_SCOPE / living.reference))
        if found is not None:
            return found
    base = root / "shadows" / LEGACY_SCOPE
    if not base.is_dir() or base.is_symlink():
        return None
    candidates = []
    for path in base.rglob("*.json"):
        if path.is_symlink() or not path.is_file():
            continue
        try:
            shadow = json.loads(path.read_text(encoding="utf-8"))
            entries = shadow["entries"]
            values = {name: entry["value"] for name, entry in entries.items()}
            active = all(entries[name]["active_at_retirement"] is True
                         for name in LEGACY_ALIGNMENT_PARAMETERS.values())
        except (OSError, UnicodeDecodeError, ValueError, KeyError, TypeError, AttributeError):
            continue
        found = _legacy_from_values(values, str(path))
        if found is not None:
            candidates.append((active, path.stat().st_mtime, found))
    if not candidates:
        return None
    candidates.sort(key=lambda item: (item[0], item[1]))
    return candidates[-1][2]


def import_legacy_calibration(
    *,
    relay_status: Mapping[str, Any] | None,
    service: CalibrationServiceAdapter | None,
    environment: Mapping[str, str] | None = None,
    now: Callable[[], datetime] | None = None,
) -> tuple[bool, str, dict[str, Any]]:
    """The one-time migration: (imported, what happened, details).

    It writes the calibration file only when none exists and the legacy
    alignment is not zero, then has the relay reload it. It never replaces a
    calibration file, so it can never repeat itself.
    """

    environment = environment if environment is not None else os.environ
    target = _target(relay_status, environment)
    if isinstance(target, str):
        return False, f"nothing imported: {target}", {}
    path, rigid_body_id = target
    details: dict[str, Any] = {"calibration_file": str(path), "rigid_body_id": rigid_body_id}
    if path.exists() or path.is_symlink():
        return False, (
            f"nothing imported: a calibration file already exists at {path}; an import never replaces one "
            "(remove it first only to withdraw that calibration)"
        ), details
    legacy = find_legacy_calibration(environment)
    if legacy is None:
        return False, (
            "nothing imported: the opti_track living parameter set holds no body alignment (neither in the "
            "active set nor in a retired-value shadow); calibrate with iii opti-track calibrate"
        ), details
    details.update(
        legacy_source=legacy.source,
        roll_deg=legacy.roll_deg,
        pitch_deg=legacy.pitch_deg,
        yaw_deg=legacy.yaw_deg,
        legacy_rigid_body_id=legacy.rigid_body_id,
    )
    if legacy.is_zero():
        return False, (
            f"nothing imported: the legacy alignment in {legacy.source} is zero, so the aircraft was never "
            "calibrated; calibration needed: iii opti-track calibrate"
        ), details
    if legacy.rigid_body_id is not None and legacy.rigid_body_id != rigid_body_id:
        return False, (
            f"nothing imported: the legacy alignment in {legacy.source} belongs to rigid body "
            f"{legacy.rigid_body_id}, the relay runs rigid body {rigid_body_id}; calibrate instead"
        ), details
    calibration = StoredCalibration(
        rigid_body_id=rigid_body_id,
        roll_deg=legacy.roll_deg,
        pitch_deg=legacy.pitch_deg,
        yaw_deg=legacy.yaw_deg,
        source="legacy-import",
        imported_at=_iso_now(now or _utc_now),
        imported_from=legacy.source,
        note="body alignment from the retired /opti_track/pose_relay/body_alignment_* parameters",
    )
    try:
        write_calibration(path, calibration)
    except (CalibrationFileError, OSError) as exc:
        return False, f"nothing imported: {path} could not be written: {exc}", details
    return True, (
        f"imported {calibration.alignment_text()} for rigid body {rigid_body_id} from {legacy.source} "
        f"into {path}; " + _reload(service)
    ), details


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
        for field in _TEXT_FIELDS:
            status[field] = values.get(field) or None
        status["rigid_body_id"] = _integer(values.get("rigid_body_id"))
        status["calibrated"] = _flag(values.get("calibrated"))
        status["result_saved"] = _flag(values.get("result_saved"))
        persist = False
        with self._lock:
            self._status = status
            self._status_at = _utc_now()
            session = status["session_id"]
            if status["state"] == "succeeded" and session and session not in self._persisted:
                if status["result_saved"]:
                    # Saved before (this runtime restarted since): never again.
                    self._persisted[session] = (True, f"saved to {status.get('calibration_file')}")
                else:
                    self._persisted[session] = (None, "saving the calibration")
                    persist = True
        if persist:
            self.run_in_background(lambda: self._persist(status))
        elif status["state"] in _HOLD_ENDING_STATES:
            self.end_hold()

    def relay_status(self) -> dict[str, Any] | None:
        """The relay's newest calibration status (its rigid body and calibration file)."""
        with self._lock:
            return dict(self._status) if self._status else None

    def _persist(self, status: dict[str, Any]) -> None:
        session = status["session_id"]
        if self.persister is None:
            outcome = (False, "the runtime cannot save the calibration")
        else:
            try:
                outcome = self.persister.persist(status)
            except Exception as exc:  # noqa: BLE001 - reported to the operator
                outcome = (False, f"the calibration was not saved: {exc}")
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
                    "calibration_file": status.get("calibration_file"),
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
        status.pop("result_saved", None)
        return OptiTrackCalibrationState(
            **status,
            freshness=freshness,
            timestamp=status_at,
            persisted=persisted[0] if persisted else None,
            persist_message=persisted[1] if persisted else None,
        )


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
    environment: Mapping[str, str] | None = None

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
        registry.register_action(
            CommandId.OPTI_TRACK_CALIBRATION_IMPORT.value,
            self.handle,
            permission=HandlerPermission.MUTATING,
            transport="ros_service",
            summary="Import the body alignment of the retired opti_track parameters once",
        )

    def handle(self, request: CommandRequest) -> ActionStartResponse:
        starting = request.command_id == CommandId.OPTI_TRACK_CALIBRATION_START.value
        importing = request.command_id == CommandId.OPTI_TRACK_CALIBRATION_IMPORT.value
        if self.profile not in CALIBRATION_PROFILES:
            return self._reject(
                request,
                f"the OptiTrack body-alignment calibration exists only in the opti_track profile, not {self.profile}",
                ErrorCode.PROFILE_RESTRICTED,
            )
        if (starting or importing) and self.mutation_gate is not None:
            reason = self.mutation_gate.rejection_reason(request.command_id)
            if reason is not None:
                return self._reject(request, reason, ErrorCode.FORBIDDEN)
        if importing:
            return self._import(request)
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

    def _import(self, request: CommandRequest) -> ActionStartResponse:
        imported, message, details = import_legacy_calibration(
            relay_status=self.monitor.relay_status(),
            service=self.service,
            environment=self.environment,
        )
        if not imported:
            return self._reject(request, message, ErrorCode.CONFLICT, details=details)
        self.event_log.record_command_decision(
            command_id=request.command_id,
            request_id=request.request_id,
            accepted=True,
            reason=message,
            source=EventSource.RUNTIME,
            client_label=request.client_label,
            mutating=True,
            details=details,
        )
        return ActionStartResponse(
            request_id=request.request_id,
            command_id=request.command_id,
            accepted=True,
            started=False,
            message=message,
            result={"import": details},
        )

    def _reject(
        self, request: CommandRequest, reason: str, code: ErrorCode, *, details: dict[str, Any] | None = None
    ) -> ActionStartResponse:
        self.event_log.record_command_decision(
            command_id=request.command_id,
            request_id=request.request_id,
            accepted=False,
            reason=reason,
            source=EventSource.RUNTIME,
            client_label=request.client_label,
            mutating=True,
            details=details or {},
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
                details=details or {},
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
    environment: Mapping[str, str] | None = None,
) -> OptiTrackCalibrationCommandHandlers:
    handlers = OptiTrackCalibrationCommandHandlers(
        service=service,
        monitor=monitor,
        event_log=event_log,
        profile=profile,
        mutation_gate=mutation_gate,
        arming_holds=arming_holds,
        environment=environment,
    )
    handlers.register(registry)
    return handlers

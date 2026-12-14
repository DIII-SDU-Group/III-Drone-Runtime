"""FastAPI application factory for iii-runtime-api."""

from __future__ import annotations

import os
import asyncio
from dataclasses import dataclass
from datetime import datetime, timezone
import functools
import logging
from pathlib import Path
import re
import threading
import uuid


AIRCRAFT_PROFILES = {"real", "opti_track", "hil"}
# The PX4 parameter baseline's arming hold: the write, the reboot and PX4's return.
PX4_PARAMETER_BASELINE_HOLD_TIMEOUT_S = 300.0
LIFECYCLE_LOGGER = logging.getLogger("iii_drone_runtime.lifecycle")
LIVE_STATE_LOGGER = logging.getLogger("iii_drone_runtime.live_state")
# The configuration domain is published when it changes, checked this often.
CONFIGURATION_REFRESH_SECONDS = 2.0
# The preflight's recording storage item needs this much free space.
CRITICAL_FREE_SPACE_BYTES = 1 << 30
# ``iii flight-data pull --px4-log``: the selectors the system daemon resolves.
PX4_LOG_SELECTOR_KINDS = ("latest", "latest_flown", "id", "time")


from fastapi import (
    Body,
    Depends,
    FastAPI,
    HTTPException,
    Query,
    Request,
    WebSocket,
    WebSocketDisconnect,
    status,
)
from fastapi.responses import JSONResponse
from pydantic import BaseModel

from iii_drone_contracts import (
    ActionStartResponse,
    ApiIdentity,
    BatteryPolicyState,
    CommandRejection,
    CommandRequest,
    CommandResponse,
    CommandResultMessage,
    CommandId,
    ConfigurationApplyRequest,
    ConfigurationDomainState,
    ControlDomainState,
    DomainName,
    ErrorCode,
    EventSource,
    FlightDataDomainState,
    FlightDataStatus,
    FlightTimeline,
    GenericDomainState,
    InspectionPreflight,
    InspectionPreflightItem,
    MapState,
    MissionDomainState,
    OperationDomainState,
    OperationalSafetyState,
    OperatorEvent,
    OperatorStatePatch,
    PayloadDomainState,
    PerceptionDomainState,
    PowerlineDomainState,
    SimulationDomainState,
    ServiceCallRequest,
    ServiceCallResponse,
    SnapshotDownloadRequest,
    SnapshotLoadRequest,
    SnapshotSaveRequest,
    SnapshotSetDefaultRequest,
    SystemDomainState,
    VehicleDomainState,
)

from .clock_sync import ChronyClockMonitor
from .configuration import (
    ConfigurationRuntimeController,
    ConfigurationServerUnavailable,
    ConfigurationPermissionGate,
    ConfigurationServerAdapter,
    RosConfigurationServerAdapter,
    manifest_parameter_value,
    manifest_parameter_values,
    register_configuration_command_handlers,
)
from .configuration_living import LivingSetError, LivingSetMissing, read_living_set
from .configuration_sync import register_configuration_sync_route
from .custom_operations import (
    POSITION_FRAMES,
    NonblockingCustomOperationClient,
    OperationEvent,
    OperationReadinessContext,
    RosCustomOperationTransport,
)
from .dispatch import DispatchRegistry
from .events import RuntimeEventLog
from .external_vision import (
    EXTERNAL_VISION_PROFILES,
    ExternalVisionMonitor,
    external_vision_preflight_items,
)
from .flight_commands import (
    ControlModeCommandAdapter,
    ControlTransitionTracker,
    DroneAwarenessCache,
    FlightCommandGate,
    HoldInterruptionReconciler,
    Px4NavStateModeAdapter,
    register_flight_mode_command_handlers,
)
from .flight_data import FLIGHT_DATA_ROOT, FlightTree, valid_flight_id
from .flight_data_monitor import (
    STATUS_STALE_SECONDS,
    FlightDataMonitor,
    annotate_px4_reboot,
    register_flight_data_command_handlers,
)
from .iii_state import IiiLifecycle
from .lifecycle_progress import LifecycleProgressMonitor
from .logs import LOGS, LogSession, LogSourceProvider, resolve_log_session
from .map_state import RuntimeMapAggregator
from .mission_status import MissionStatusCache, reconcile_mission_activity
from .mission_catalog import (
    MissionCatalogSelectionGate,
    MissionCatalogServiceAdapter,
    MissionModeActivationPolicy,
    RosMissionCatalogServiceAdapter,
    register_mission_catalog_command_handlers,
)
from .mission_intents import (
    MissionIntentServiceAdapter,
    RosMissionIntentServiceAdapter,
    register_mission_intent_command_handlers,
)
from .mdns import RuntimeApiAdvertiser
from .operation_status import CustomOperationStatusCache
from .operation_commands import register_custom_operation_command_handlers
from .opti_track_calibration import (
    CALIBRATION_PROFILES,
    CalibrationServiceAdapter,
    FileAlignmentPersister,
    OptiTrackCalibrationMonitor,
    RosCalibrationServiceAdapter,
    register_opti_track_calibration_command_handlers,
)
from .cable_hold import RuntimeCableHold
from .payload import (
    GripperServiceAdapter,
    PayloadPermissionGate,
    PayloadStatusCache,
    RosGripperServiceAdapter,
    gripper_open_precheck,
    override_refusal,
    register_payload_command_handlers,
)
from .perception import (
    OperationalPermissionGate,
    PerceptionStatusCache,
    PLMapperServiceAdapter,
    RosPLMapperServiceAdapter,
    PowerlineOverviewServiceAdapter,
    PylonOverviewServiceAdapter,
    RosPowerlineOverviewServiceAdapter,
    RosPylonOverviewServiceAdapter,
    register_perception_command_handlers,
)
from .profile_policy import (
    PAYLOAD_CONTROL,
    POWERLINE_PERCEPTION,
    RuntimeProfilePolicy,
)
from .px4_adapter import (
    PersistentPx4CommandAdapter,
    px4_link_endpoint,
    register_px4_command_handlers,
)
from .px4_state import (
    FusedPx4StateProvider,
    arming_checks_failed_reason,
    px4_check_failures_text,
    HilPx4BatteryStatusRelay,
    HilSimBatteryChargeRelay,
    RosPx4StateCache,
)
from . import requesters
from .runtime_commands import RuntimeCommandHandlers, daemon_stop_refusal
from .px4_parameters import Px4ParameterBaseline
from .px4_reboot import COMMAND_ID as PX4_REBOOT_COMMAND_ID, Px4Reboot
from .safety import RuntimeMutationGate, vehicle_safety_state
from .session import SessionMetadata
from .session_logs import RuntimeSessionLogs
from .arming_holds import (
    PX4_PARAMETER_BASELINE,
    ArmingHoldUnavailable,
    RuntimeArmingHolds,
)
from .arming_lease import register_arming_hold_route
from .simulation import SimulationRuntimeController
from .state_bus import RuntimeStateBus
from .supervision_health import SupervisionHealthCache
from .system_adapter import RuntimeSystemAdapter
from ..ros_lifecycle import RuntimeRosExecutor
from ..async_runtime import run_blocking_refresh_periodically
from iii_drone_contracts.px4_parameters import Px4ParameterReading

# A PX4 parameter name: up to 16 letters, digits and underscores.
_PX4_PARAMETER_NAME = re.compile(r"[A-Za-z0-9_]{1,16}")

# The preflight items that are evidence for a mission capability
# (mission specification required_capabilities).
PREFLIGHT_ITEM_CAPABILITIES = {
    "perception": "perception",
    "powerline": "overview",
    "pylons": "overview",
    "start_geometry": "overview",
    "payload": "payload",
}
EVERY_MISSION_CAPABILITY = ("payload", "perception", "overview")


def _executor_in_charge(value: object) -> int | None:
    try:
        return None if value is None else int(value)
    except (TypeError, ValueError):  # silent: not a valid value; the fallback stands in
        return None


def mission_required_capabilities(
    state: MissionDomainState, *, unknown: tuple[str, ...] = EVERY_MISSION_CAPABILITY
) -> set[str]:
    """The selected mission's required capabilities; ``unknown`` while not reported."""
    required = (getattr(state, "latest", None) or {}).get("required_capabilities")
    if not isinstance(required, list):
        return set(unknown)
    return {str(capability) for capability in required}


def require_inspection_preflight(state: MissionDomainState) -> dict[str, object]:
    """Reject activation unless every server-derived hard gate currently passes."""
    preflight = state.preflight
    if preflight is None:
        raise RuntimeError("inspection preflight state is unavailable")
    failed = [item for item in preflight.items if item.hard_gate and not item.passed]
    if failed:
        reasons = [f"{item.label}: {item.detail or 'not ready'}" for item in failed]
        raise RuntimeError("inspection preflight failed: " + "; ".join(reasons))
    return {
        "ready": True,
        "checked_items": len(preflight.items),
        "hard_gates": sum(1 for item in preflight.items if item.hard_gate),
    }


def _manifest_parameter_value(manifest: object, name: str) -> object | None:
    return manifest_parameter_value(manifest, name)


@dataclass(frozen=True)
class RuntimeApiSettings:
    runtime_id: str = "iii-runtime"
    runtime_name: str = "III Runtime"
    profile: str | None = None
    host: str = "0.0.0.0"
    port: int = 8765
    mdns_enabled: bool = False
    mdns_instance_name: str = "III Runtime API"
    mdns_advertise_host: str | None = None
    system_id: str = "iii-drone"
    heartbeat_interval_seconds: float = 2.0
    lease_timeout_seconds: float = 8.0
    # The PX4 link's gRPC address: mavsdk_server runs as its own unit
    # (iii-px4-link.service) and the Runtime API is one of its clients.
    px4_link_endpoint: str = "127.0.0.1:50051"
    px4_system_id: int = 1
    px4_command_transport_enabled: bool = True
    log_dir: str = "/tmp/iii_drone/runtime-api"
    session_log_root: str | None = None
    session_debug_enabled: bool = False
    # The system daemon writes flight data to <flight_data_root>/<profile>/;
    # the runtime reads it there until the daemon reports its own root.
    flight_data_root: str = FLIGHT_DATA_ROOT

    @classmethod
    def from_env(cls) -> "RuntimeApiSettings":
        profile = os.environ.get("III_RUNTIME_API_PROFILE") or os.environ.get(
            "III_SYSTEM_PROFILE"
        )
        runtime_id = os.environ.get("III_RUNTIME_API_ID", "iii-runtime")
        system_id = os.environ.get("III_RUNTIME_API_SYSTEM_ID", "iii-drone")
        return cls(
            runtime_id=runtime_id,
            runtime_name=os.environ.get("III_RUNTIME_API_NAME", "III Runtime"),
            profile=profile,
            host=os.environ.get("III_RUNTIME_API_HOST", "0.0.0.0"),
            port=int(os.environ.get("III_RUNTIME_API_PORT", "8765")),
            mdns_enabled=_env_bool("III_RUNTIME_API_MDNS_ENABLED", default=True),
            mdns_instance_name=os.environ.get(
                "III_RUNTIME_API_MDNS_INSTANCE", "III Runtime API"
            ),
            mdns_advertise_host=os.environ.get("III_RUNTIME_API_MDNS_HOST")
            or os.environ.get("III_RUNTIME_API_ADVERTISE_HOST"),
            system_id=system_id,
            heartbeat_interval_seconds=float(
                os.environ.get("III_RUNTIME_API_HEARTBEAT_INTERVAL_SEC", "2")
            ),
            lease_timeout_seconds=float(
                os.environ.get("III_RUNTIME_API_SESSION_LEASE_TIMEOUT_SEC", "8")
            ),
            px4_link_endpoint=px4_link_endpoint(),
            px4_system_id=_px4_system_id_from_env(),
            px4_command_transport_enabled=os.environ.get(
                "III_RUNTIME_API_PX4_ENABLED", "1"
            ).lower()
            not in {"0", "false", "no", "off"},
            log_dir=os.environ.get(
                "III_RUNTIME_API_LOG_DIR", "/tmp/iii_drone/runtime-api"
            ),
            session_log_root=os.environ.get("III_RUNTIME_SESSION_LOG_ROOT"),
            session_debug_enabled=_env_bool("III_RUNTIME_SESSION_DEBUG", default=False),
            # Supervision's override for isolated harnesses, shared so the
            # runtime finds the flights the daemon writes.
            flight_data_root=os.environ.get("III_FLIGHT_DATA_ROOT") or FLIGHT_DATA_ROOT,
        )


class LoginRequest(BaseModel):
    client_label: str | None = None


class LoginResponse(BaseModel):
    session_token: str
    token_type: str = "bearer"


class SessionResponse(BaseModel):
    acquired_at: str
    last_heartbeat_at: str
    client_label: str | None = None
    client_address: str | None = None
    heartbeat_interval_seconds: float
    lease_timeout_seconds: float

    @classmethod
    def from_metadata(
        cls, metadata: SessionMetadata, settings: RuntimeApiSettings
    ) -> "SessionResponse":
        return cls(
            acquired_at=metadata.acquired_at.isoformat(),
            last_heartbeat_at=metadata.last_heartbeat_at.isoformat(),
            client_label=metadata.client_label,
            client_address=metadata.client_address,
            heartbeat_interval_seconds=settings.heartbeat_interval_seconds,
            lease_timeout_seconds=settings.lease_timeout_seconds,
        )


def _identity(settings: RuntimeApiSettings) -> ApiIdentity:
    return ApiIdentity(
        runtime_id=settings.runtime_id,
        runtime_name=settings.runtime_name,
        profile=settings.profile,
        host_label=settings.system_id,
        capabilities=RuntimeProfilePolicy(settings.profile).capabilities(),
    )


def _env_bool(name: str, *, default: bool) -> bool:
    value = os.environ.get(name)
    if value is None:
        return default
    return value.strip().lower() in {"1", "true", "yes", "on"}


def _px4_system_id_from_env() -> int:
    value = int(os.environ.get("III_RUNTIME_API_PX4_SYSTEM_ID", "1"))
    if not 1 <= value <= 255:
        raise ValueError("III_RUNTIME_API_PX4_SYSTEM_ID must be between 1 and 255")
    return value


def _telemetry_field_ready(
    vehicle: VehicleDomainState,
    name: str,
    predicate=lambda value: value is True,
    *,
    require_fresh: bool = True,
) -> bool:
    evidence = vehicle.telemetry_fields.get(name)
    return bool(
        evidence
        and (not require_fresh or evidence.freshness == "fresh")
        and evidence.source_availability == "available"
        and not evidence.disagreement
        and predicate(evidence.value)
    )


def _optional_rclpy():
    try:
        import rclpy
        import rclpy.executors
    except Exception:  # silent: not installed in this environment; the fallback stands in
        return None
    return rclpy


def create_app(
    settings: RuntimeApiSettings | None = None,
    system_adapter: RuntimeSystemAdapter | None = None,
    state_bus: RuntimeStateBus | None = None,
    dispatch_registry: DispatchRegistry | None = None,
    mutation_gate: RuntimeMutationGate | None = None,
    log_provider: LogSourceProvider | None = None,
    map_aggregator: RuntimeMapAggregator | None = None,
    simulation_controller: SimulationRuntimeController | None = None,
    supervision_health: SupervisionHealthCache | None = None,
    mission_status: MissionStatusCache | None = None,
    mission_catalog_service: MissionCatalogServiceAdapter | None = None,
    mission_intent_service: MissionIntentServiceAdapter | None = None,
    operation_status: CustomOperationStatusCache | None = None,
    custom_operation_client: NonblockingCustomOperationClient | None = None,
    custom_operation_transport: object | None = None,
    payload_status: PayloadStatusCache | None = None,
    gripper_service: GripperServiceAdapter | None = None,
    opti_track_calibration_service: CalibrationServiceAdapter | None = None,
    perception_status: PerceptionStatusCache | None = None,
    pl_mapper_service: PLMapperServiceAdapter | None = None,
    powerline_overview_service: PowerlineOverviewServiceAdapter | None = None,
    pylon_overview_service: PylonOverviewServiceAdapter | None = None,
    flight_data_monitor: FlightDataMonitor | None = None,
    configuration_adapter: ConfigurationServerAdapter | None = None,
    px4_adapter: PersistentPx4CommandAdapter | None = None,
    px4_parameter_baseline: Px4ParameterBaseline | None = None,
    px4_reboot: Px4Reboot | None = None,
    px4_ros_state: RosPx4StateCache | None = None,
    px4_state_provider: FusedPx4StateProvider | None = None,
    drone_awareness: DroneAwarenessCache | None = None,
    flight_gate: FlightCommandGate | None = None,
    control_transition_tracker: ControlTransitionTracker | None = None,
    control_mode_adapter: ControlModeCommandAdapter | None = None,
    hold_reconciler: HoldInterruptionReconciler | None = None,
    mdns_advertiser: RuntimeApiAdvertiser | None = None,
    ros_executor: RuntimeRosExecutor | None = None,
    clock_monitor: ChronyClockMonitor | None = None,
    arming_holds: RuntimeArmingHolds | None = None,
) -> FastAPI:
    runtime_settings = settings or RuntimeApiSettings.from_env()
    runtime_profile_policy = RuntimeProfilePolicy(runtime_settings.profile)
    runtime_capabilities = runtime_profile_policy.capabilities()
    runtime_session_logs = (
        RuntimeSessionLogs(
            Path(runtime_settings.session_log_root),
            debug_enabled=runtime_settings.session_debug_enabled,
        )
        if runtime_settings.session_log_root
        else None
    )
    event_log = RuntimeEventLog(
        sink=runtime_session_logs.append if runtime_session_logs is not None else None
    )
    runtime_system = system_adapter or RuntimeSystemAdapter()
    # Each daemon request names the HTTP request it serves (requesters).
    if getattr(runtime_system.daemon_client, "requester_provider", "absent") is None:
        runtime_system.daemon_client.requester_provider = requesters.for_daemon
    # The daemon's lifecycle operations, step by step, for the GUI (the system
    # domain's lifecycle_operation) and the remote CLI; published below.
    runtime_lifecycle_progress = LifecycleProgressMonitor(getattr(runtime_system, "daemon_client", None))
    runtime_clock = clock_monitor or ChronyClockMonitor(
        enabled=runtime_settings.profile in AIRCRAFT_PROFILES
    )
    runtime_state_bus = state_bus or RuntimeStateBus()
    # Whether III runs, as last observed (once a second).
    runtime_lifecycle = IiiLifecycle()

    def publish_runtime_event(
        category: str, message: str, severity: str, details: dict | None = None
    ) -> None:
        event = event_log.append(
            OperatorEvent(
                event_id=str(uuid.uuid4()),
                source=EventSource.RUNTIME,
                category=category,
                severity=severity,
                message=message,
                details=details or {},
            )
        )
        _schedule_on_runtime_loop(runtime_state_bus.send_event(event))

    # Flight data is the system daemon's: its status (read once a second),
    # its changes as operator events, and the flights in the tree.
    runtime_flight_data = flight_data_monitor or FlightDataMonitor(
        status_reader=getattr(
            getattr(runtime_system, "daemon_client", None), "flight_data_status", None
        ),
        tree=FlightTree(
            root=runtime_settings.flight_data_root, profile=runtime_settings.profile
        ),
        download_requester=getattr(
            getattr(runtime_system, "daemon_client", None), "flight_data_px4_download", None
        ),
        cut_requester=getattr(
            getattr(runtime_system, "daemon_client", None), "flight_data_cut", None
        ),
    )
    if runtime_flight_data.event_sink is None:
        runtime_flight_data.event_sink = publish_runtime_event

    def active_log_session() -> LogSession | None:
        """The open flight's logs (the daemon's), else the newest flight's."""
        flight_data = runtime_flight_data.status()
        flight = flight_data.flight if flight_data is not None else None
        if flight is not None and flight.dir:
            session_id, session_dir = flight.id, str(Path(flight.dir) / LOGS)
        else:
            status = runtime_lifecycle.status()
            session_id = getattr(status, "log_session_id", None)
            session_dir = getattr(status, "log_session_dir", None)
        return resolve_log_session(
            session_id=session_id,
            session_dir=session_dir,
            profile_root=runtime_flight_data.tree.profile_root,
        )

    runtime_log_sources = log_provider or LogSourceProvider(session=active_log_session)
    # The session the system state names, resolved once per lifecycle look
    # rather than at every (several per second) system state build.
    observed_log_session: dict[str, object] = {}

    def system_log_session() -> LogSession | None:
        if "session" not in observed_log_session:
            observed_log_session["session"] = active_log_session()
        return observed_log_session["session"]  # type: ignore[return-value]

    def entity_log_dir(entity_id: str) -> str:
        session = active_log_session()
        try:
            return runtime_system.log_dir(
                entity_id, session_dir=session.directory if session else None
            )
        except TypeError:  # silent: not a valid value; the fallback stands in
            # A system adapter without session folders.
            return runtime_system.log_dir(entity_id)

    def tail_log_source(source_id: str, *, lines: int) -> list[dict]:
        try:
            return runtime_log_sources.tail(source_id, lines=lines)
        except KeyError:  # silent: not a valid value; the fallback stands in
            return runtime_log_sources.tail_directory(
                source_id, Path(entity_log_dir(source_id)), lines=lines
            )
    runtime_map = map_aggregator or RuntimeMapAggregator()
    runtime_simulation = simulation_controller or SimulationRuntimeController(
        profile=runtime_settings.profile
    )
    runtime_supervision_health = supervision_health or SupervisionHealthCache()
    runtime_mission_status = mission_status or MissionStatusCache()
    # A mission refused for a missing capability names supervision's reason
    # for each entity of it that is down (automatic recovery, its attempt).
    if hasattr(runtime_mission_status, "set_capability_reasons") and hasattr(
        runtime_supervision_health, "capability_reasons"
    ):
        runtime_mission_status.set_capability_reasons(runtime_supervision_health.capability_reasons)
    runtime_operation_status = operation_status or CustomOperationStatusCache()
    runtime_payload_status = payload_status or PayloadStatusCache()
    runtime_perception_status = perception_status or PerceptionStatusCache()
    # A client of the PX4 link for flight commands, telemetry and parameters.
    runtime_px4_adapter = px4_adapter or PersistentPx4CommandAdapter(
        endpoint=runtime_settings.px4_link_endpoint,
        enabled=runtime_settings.px4_command_transport_enabled,
    )
    runtime_px4_ros_state = px4_ros_state or RosPx4StateCache()
    # The pose relay's calibration services; the ROS node is bound late (the
    # executor is built further down).
    runtime_opti_track_calibration_service = opti_track_calibration_service or RosCalibrationServiceAdapter(
        node_provider=lambda: runtime_ros_executor.node
    )
    # A successful calibration is saved to the relay's calibration file (host
    # state, not a managed parameter), and the relay reloads it.
    runtime_opti_track_calibration = OptiTrackCalibrationMonitor(
        enabled=runtime_settings.profile in CALIBRATION_PROFILES,
        persister=FileAlignmentPersister(service=runtime_opti_track_calibration_service),
        event_log=event_log,
    )
    runtime_external_vision = ExternalVisionMonitor(
        enabled=runtime_settings.profile in EXTERNAL_VISION_PROFILES,
        calibration=runtime_opti_track_calibration,
    )
    runtime_hil_charge_relay = HilSimBatteryChargeRelay(
        enabled=runtime_settings.profile == "hil"
    )
    runtime_hil_battery_status_relay = HilPx4BatteryStatusRelay(
        enabled=runtime_settings.profile == "hil"
    )

    def px4_registered_mode_label(nav_state_id: int) -> str | None:
        if nav_state_id in runtime_mission_status.registered_mode_ids():
            return "mission"
        custom_operation_mode_id = runtime_operation_status.mode_id()
        if (
            custom_operation_mode_id is not None
            and nav_state_id == custom_operation_mode_id
        ):
            return "custom_operation"
        return None

    runtime_px4_state = px4_state_provider or FusedPx4StateProvider(
        command_adapter=runtime_px4_adapter,
        ros_state=runtime_px4_ros_state,
        mode_label_provider=px4_registered_mode_label,
        external_vision=runtime_external_vision,
    )
    # Ground-only mutations this API runs itself (the OptiTrack calibration
    # start) need live disarmed-and-landed evidence (the gate itself lets the
    # virtual HIL/SIM profiles through). Runtime lifecycle commands are not
    # gated here: the system daemon refuses the in-flight ones for every entry
    # point alike (arming audit D1).
    runtime_mutation_gate = mutation_gate
    if runtime_mutation_gate is None and runtime_settings.profile in AIRCRAFT_PROFILES:
        runtime_mutation_gate = RuntimeMutationGate(
            profile=runtime_settings.profile,
            state_provider=lambda: vehicle_safety_state(runtime_px4_state.state()),
        )
    # The flight controller reboot goes through the system daemon, which
    # owns the PX4 link (iii px4 reboot); the Runtime API adds its own
    # vehicle gate and the parameter baseline's write lock.
    runtime_px4_reboot = px4_reboot or Px4Reboot(
        daemon=getattr(runtime_system, "daemon_client", None),
        vehicle_reason=lambda: RuntimeMutationGate(
            vehicle_safety_state(runtime_px4_state.state())
        ).rejection_reason(PX4_REBOOT_COMMAND_ID),
        baseline_applying=lambda: bool(
            getattr(runtime_px4_baseline, "applying", lambda: False)()
        ),
    )
    runtime_px4_baseline = px4_parameter_baseline or Px4ParameterBaseline(
        profile=runtime_settings.profile,
        adapter=runtime_px4_adapter,
        # Its reboot takes the same path, with the same refusals.
        rebooter=lambda: runtime_px4_reboot.reboot_and_wait(),
    )
    runtime_drone_awareness = drone_awareness or DroneAwarenessCache()
    # Read-only: the payload state names the evidence that the aircraft may
    # hang on the cable (api.cable_hold). It refuses nothing.
    runtime_cable_hold = RuntimeCableHold(
        gripper_reading=lambda: runtime_payload_status.gripper_reading(),
        awareness_state=lambda: runtime_drone_awareness.state(),
        mission_mode=lambda: runtime_mission_status.active_mode_key(),
    )
    if getattr(runtime_payload_status, "cable_hold_provider", None) is None:
        runtime_payload_status.cable_hold_provider = runtime_cable_hold.reason
    runtime_mdns_advertiser = mdns_advertiser
    runtime_ros_executor = ros_executor or RuntimeRosExecutor(
        rclpy_module=_optional_rclpy(),
        event_log=event_log,
    )
    # The Runtime's holds at III's arming authority (api.arming_holds).
    runtime_arming_holds = arming_holds or RuntimeArmingHolds(
        node_provider=lambda: runtime_ros_executor.node
    )
    runtime_mission_catalog_service = (
        mission_catalog_service
        or RosMissionCatalogServiceAdapter(
            node_provider=lambda: runtime_ros_executor.node
        )
    )
    runtime_mode_activation = MissionModeActivationPolicy(
        service=runtime_mission_catalog_service
    )
    if runtime_mdns_advertiser is None and runtime_settings.mdns_enabled:
        runtime_mdns_advertiser = RuntimeApiAdvertiser(
            runtime_id=runtime_settings.runtime_id,
            runtime_name=runtime_settings.runtime_name,
            profile=runtime_settings.profile,
            bind_host=runtime_settings.host,
            port=runtime_settings.port,
            instance_name=runtime_settings.mdns_instance_name,
            system_id=runtime_settings.system_id,
            advertise_host=runtime_settings.mdns_advertise_host,
        )
    runtime_transition_tracker = (
        control_transition_tracker or ControlTransitionTracker()
    )
    runtime_state_dir = os.environ.get("III_SYSTEM_RUNTIME_DIR")
    runtime_hold_reconciler = hold_reconciler or HoldInterruptionReconciler(
        mission_state_provider=lambda: effective_mission_state(),
        operation_state_provider=lambda: operation_domain_state(),
        event_log=event_log,
        state_path=(
            (Path(runtime_state_dir) / "runtime_api_hold_interruption.json")
            if runtime_state_dir
            else None
        ),
    )

    def effective_system_state() -> SystemDomainState:
        state = supervised_system_state()
        state.lifecycle_operation = runtime_lifecycle_progress.latest()
        state.capabilities = runtime_capabilities
        state.iii_state = runtime_lifecycle.state()
        session = system_log_session()
        state.log_session_id = session.session_id if session else None
        state.log_session_dir = str(session.directory) if session else None
        return state

    def supervised_system_state() -> SystemDomainState:
        state = runtime_supervision_health.state()
        status = shared_runtime_system_status()
        fallback_available = status.daemon_socket_state == "responding"
        if state.source_availability != "unavailable" and not fallback_available:
            return state

        if state.source_availability != "unavailable" and fallback_available:
            daemon_overrides = (
                status.runtime_booted is not None
                and status.runtime_booted != state.booted
            ) or (
                status.system_active is not None
                and status.system_active != state.active
            )
            if not daemon_overrides:
                return state
            latest = dict(state.latest)
            latest["runtime_status"] = status.as_dict()
            return SystemDomainState(
                source_label="supervision_health+daemon_socket",
                freshness=state.freshness,
                source_availability=state.source_availability,
                degraded_reason=state.degraded_reason,
                latest=latest,
                api_state=status.api_state or state.api_state,
                daemon_state=status.daemon_socket_state or state.daemon_state,
                booted=(
                    status.runtime_booted
                    if status.runtime_booted is not None
                    else state.booted
                ),
                active=(
                    status.system_active
                    if status.system_active is not None
                    else state.active
                ),
            )

        return SystemDomainState(
            source_label="daemon_socket",
            freshness="fresh" if fallback_available else "unknown",
            source_availability="available" if fallback_available else "unavailable",
            degraded_reason=status.error,
            latest={"runtime_status": status.as_dict()},
            api_state=status.api_state,
            daemon_state=status.daemon_socket_state,
            booted=status.runtime_booted,
            active=status.system_active,
        )

    def vehicle_state_with_awareness() -> VehicleDomainState:
        state = runtime_px4_state.state()
        state.latest["combined_drone_awareness"] = (
            runtime_drone_awareness.state().as_dict()
        )
        # A planned flight controller reboot explains a lost PX4 link.
        reboot_reader = getattr(runtime_flight_data, "px4_reboot", None)
        annotate_px4_reboot(state, reboot_reader() if callable(reboot_reader) else None)
        return state

    def px4_mode_label() -> str:
        vehicle = runtime_px4_state.state()
        value = vehicle.nav_state or vehicle.flight_mode or ""
        return str(value).strip().lower()

    # Every mission-state read inside one state refresh shares one build. The
    # 2 Hz vehicle-control refresh read the mission state through its
    # permission gates four to five times per tick and rebuilt it each time
    # (a recorder status service call, a ROS graph query, a daemon request and
    # the preflight checks): on the Pi a fifth of the runtime API's CPU, and
    # ~10 recorder status calls per second. Reads outside a refresh (requests,
    # commands) still build their own.
    # The same holds for the daemon's runtime_status: the system state is read
    # by the mission state, every permission gate and the system domain, each
    # a daemon request (and a setup-drift check in the daemon); about ten per
    # second on an idle Pi (2026-12-14). One refresh reads it once.
    mission_state_scope = threading.local()

    def sharing_one_mission_state(refresh):
        @functools.wraps(refresh)
        def wrapper(*args, **kwargs):
            if getattr(mission_state_scope, "active", False):
                return refresh(*args, **kwargs)
            mission_state_scope.active = True
            mission_state_scope.state = None
            mission_state_scope.system_status = None
            try:
                return refresh(*args, **kwargs)
            finally:
                mission_state_scope.active = False
                mission_state_scope.state = None
                mission_state_scope.system_status = None

        return wrapper

    def shared_runtime_system_status():
        """The daemon's status: once per refresh inside one, else read now."""
        if not getattr(mission_state_scope, "active", False):
            return runtime_system.status()
        if mission_state_scope.system_status is None:
            mission_state_scope.system_status = runtime_system.status()
        return mission_state_scope.system_status

    def effective_mission_state() -> MissionDomainState:
        if not getattr(mission_state_scope, "active", False):
            return build_effective_mission_state()
        if mission_state_scope.state is None:
            mission_state_scope.state = build_effective_mission_state()
        return mission_state_scope.state

    def build_effective_mission_state() -> MissionDomainState:
        system_state = effective_system_state()
        runtime_mission_status.set_system_running(
            bool(system_state.booted and system_state.active)
        )
        state = runtime_mission_status.state()
        latest = dict(state.latest)
        # Stored overviews are evidence for a mission that requires them only.
        latest["overview_rejections"] = (
            runtime_perception_status.mission_overview_rejections()
            if runtime_capabilities.overviews_available
            and "overview" in mission_required_capabilities(state)
            else []
        )
        state.latest = latest
        vehicle = runtime_px4_state.state()
        ros_vehicle = vehicle.latest.get("ros_uxrce", {}) if isinstance(vehicle.latest, dict) else {}
        state = reconcile_mission_activity(
            state,
            px4_mode=px4_mode_label(),
            executor_in_charge=(
                _executor_in_charge(ros_vehicle.get("executor_in_charge"))
                if isinstance(ros_vehicle, dict) and ros_vehicle.get("available") is True
                else None
            ),
        )
        powerline = runtime_perception_status.powerline_state()
        # Read once a second by the lifecycle tick; read here only when that
        # has not happened (a gate must not wait on a silent daemon).
        flight_data = runtime_flight_data.status(max_age_seconds=STATUS_STALE_SECONDS)
        threshold_name = "/inspection_demo/battery_voltage_threshold_v"
        debounce_name = "/inspection_demo/battery_voltage_debounce_s"
        try:
            battery_parameters = manifest_parameter_values(
                runtime_configuration.adapter, (threshold_name, debounce_name)
            )
            threshold_v = battery_parameters[threshold_name]
            debounce_s = battery_parameters[debounce_name]
            configuration_available = True
            configuration_detail = None
        except Exception as exc:
            threshold_v = None
            debounce_s = None
            configuration_available = False
            configuration_detail = str(exc)
        warning = vehicle.battery_warning
        level = (
            "critical"
            if warning is not None and warning >= 2
            else "low" if warning == 1 else "normal" if warning == 0 else "unknown"
        )
        battery_evidence = vehicle.telemetry_fields.get("battery_voltage_v")
        battery_fresh = (
            battery_evidence is not None and battery_evidence.freshness == "fresh"
        )
        state.battery_policy = BatteryPolicyState(
            level=level,
            recharge_imminent=(
                (vehicle.battery_voltage_v <= threshold_v)
                if battery_fresh
                and vehicle.battery_voltage_v is not None
                and isinstance(threshold_v, (int, float))
                else None
            ),
            recharge_threshold_value=(
                float(threshold_v) if isinstance(threshold_v, (int, float)) else None
            ),
            debounce_seconds=(
                float(debounce_s) if isinstance(debounce_s, (int, float)) else None
            ),
        )
        eligibility = state.inspection_start_eligibility

        def field_ready(name: str, predicate=lambda value: value is True) -> bool:
            return _telemetry_field_ready(vehicle, name, predicate)

        perception_state = runtime_perception_status.perception_state()
        payload_state = runtime_payload_status.state()
        transition_state = runtime_transition_tracker.control_state()
        transition_state.latest["hold_interruption"] = runtime_hold_reconciler.state()
        transition_state.latest["mission_hold_termination"] = (
            runtime_hold_reconciler.completed_interruption("mission")
        )
        active_mode = next(
            (mode for mode in state.modes if mode.active or mode.tree_running), None
        )
        failed_mode = next(
            (
                mode
                for mode in state.modes
                if mode.tree_finished and mode.tree_success is False
            ),
            None,
        )
        recent_context = [
            {
                "event_id": event.event_id,
                "category": event.category,
                "severity": event.severity,
                "message": event.message,
                "timestamp": event.timestamp.isoformat(),
            }
            for event in event_log.recent()[-10:]
        ]
        state.operational_safety = classify_operational_safety(
            vehicle=vehicle,
            transition_state=transition_state,
            failed_mode=failed_mode,
            active_mode=active_mode,
            perception_state=perception_state,
            payload_state=payload_state,
            mission_state=state,
            recent_context=recent_context,
            perception_expected=runtime_capabilities.perception_available,
        )
        free_bytes = flight_data.storage.free_bytes if flight_data is not None else None
        storage_ready = (
            free_bytes is not None
            and free_bytes >= CRITICAL_FREE_SPACE_BYTES
            and not flight_data.storage.recording_blocked
        )
        clock = runtime_clock.state()
        items = [
            InspectionPreflightItem(
                key="system",
                label="Aircraft system active",
                passed=system_state.active is True
                and system_state.freshness == "fresh",
                source=system_state.source_label or "supervision",
                detail=system_state.degraded_reason,
            ),
            InspectionPreflightItem(
                key="vehicle_state",
                label="Fresh vehicle state",
                passed=vehicle.freshness == "fresh",
                source="px4_fusion",
                detail=vehicle.degraded_reason,
            ),
            InspectionPreflightItem(
                key="air_state",
                label="Aircraft armed and airborne",
                passed=field_ready("armed") and field_ready("in_air"),
                source="PX4 fused safety state",
            ),
            InspectionPreflightItem(
                key="gps",
                label="3D GPS fix",
                passed=field_ready(
                    "gps_fix_type", lambda value: isinstance(value, int) and value >= 3
                ),
                source="PX4 SensorGps",
                detail=f"fix {vehicle.gps_fix_type}, satellites {vehicle.satellites_used}",
            ),
            InspectionPreflightItem(
                key="position",
                label="Local/global/home position",
                passed=(
                    field_ready("local_position_valid")
                    and field_ready("global_position_valid")
                    # PX4 HomePosition is latched and may not be republished during a long flight.
                    and _telemetry_field_ready(
                        vehicle, "home_position_valid", require_fresh=False
                    )
                ),
                source="PX4 position topics",
            ),
            InspectionPreflightItem(
                key="estimator",
                label="Estimator healthy",
                passed=field_ready("estimator_healthy"),
                source="PX4 EstimatorStatus",
            ),
            InspectionPreflightItem(
                key="arming_checks",
                label="PX4 arming checks",
                passed=field_ready("arming_checks_passed"),
                source="PX4 VehicleStatus",
                detail=(
                    None if field_ready("arming_checks_passed") else px4_check_failures_text(vehicle)
                ),
            ),
            InspectionPreflightItem(
                key="manual_link",
                label="RC/manual-control link",
                passed=field_ready("rc_link_available"),
                hard_gate=False,
                source="PX4 ManualControlSetpoint",
            ),
            InspectionPreflightItem(
                key="configuration",
                label="Configuration server",
                passed=configuration_available,
                source="configuration_server",
                detail=configuration_detail,
            ),
            InspectionPreflightItem(
                key="mission_modes",
                label="Catalog-backed mission modes",
                passed=(
                    state.required_modes_registered is True
                    and state.specification.catalog_ready
                    and bool(state.specification.catalog_hash)
                    and bool(state.specification.entry_hash)
                    and state.freshness == "fresh"
                ),
                source="mission executor",
                detail=state.specification.load_error,
            ),
            InspectionPreflightItem(
                key="perception",
                label="Perception services",
                passed=perception_state.source_availability != "unavailable",
                source="perception graph",
                detail=perception_state.degraded_reason,
            ),
            InspectionPreflightItem(
                key="powerline",
                label="Stored powerline overview",
                passed=powerline.stored_overview_valid,
                source="powerline overview provider",
                detail=powerline.stored_overview_degraded_reason or powerline.degraded_reason,
            ),
            InspectionPreflightItem(
                key="pylons",
                label="Two pylon endpoints",
                passed=powerline.pylon_overview.valid,
                source="pylon overview provider",
                detail=powerline.pylon_overview.degraded_reason,
            ),
            InspectionPreflightItem(
                key="start_geometry",
                label="Inspection start geometry",
                passed=eligibility is not None and eligibility.eligible,
                source="mission executor",
                detail=(
                    "; ".join(eligibility.failure_reasons)
                    if eligibility
                    else "eligibility unavailable"
                ),
            ),
            InspectionPreflightItem(
                key="payload",
                label="Payload and gripper status",
                passed=payload_state.source_availability == "available"
                and payload_state.freshness == "fresh",
                source="charger/gripper topics",
                detail=payload_state.degraded_reason,
            ),
            InspectionPreflightItem(
                key="battery",
                label="Fresh flight battery telemetry",
                passed=field_ready(
                    "battery_voltage_v",
                    lambda value: isinstance(value, (int, float)) and value > 0,
                ),
                source="PX4 BatteryStatus",
            ),
            InspectionPreflightItem(
                key="storage",
                label="Recording storage",
                passed=storage_ready,
                source="system daemon flight data storage",
                detail=storage_detail(flight_data),
            ),
            InspectionPreflightItem(
                key="flight_recorder",
                label="Flight recorder",
                passed=recording_healthy(flight_data),
                # Advisory: the daemon records every flight by itself and its
                # loss costs the flight data, not flight safety.
                hard_gate=False,
                source="system daemon flight recording",
                detail=recording_detail(flight_data),
            ),
            InspectionPreflightItem(
                key="control_owner",
                label="Manual/Hold control before activation",
                passed=(vehicle.nav_state or "").lower()
                in {"hold", "position", "manual"},
                source="PX4 fused nav state",
                detail=f"mode {vehicle.nav_state or vehicle.flight_mode or 'unknown'}",
            ),
            InspectionPreflightItem(
                key="clock",
                label="Onboard clock settled",
                passed=clock.settled,
                hard_gate=clock.applicable,
                source="chrony",
                detail=clock.detail,
            ),
            InspectionPreflightItem(
                key="operator_link",
                label="Operator link",
                passed=True,
                hard_gate=False,
                source="developer runtime API",
                detail="onboard autonomy continues if this link is lost",
            ),
        ]
        items = mission_scoped_preflight_items(items, state, vehicle)
        if runtime_external_vision.enabled:
            # Indoors PX4 positions from external vision and the profile has
            # no payload or perception: there is no GPS, overview, powerline,
            # pylon, start-geometry or payload evidence to require.
            shared = {item.key: item for item in items}
            # A mode whose mission may arm the aircraft starts on the ground.
            if runtime_flight_gate.disarmed_ground_start(
                vehicle, state, state.latest.get("owned_mode")
            ):
                shared["air_state"] = ready_to_arm_item(vehicle)
            items = [
                shared["system"],
                shared["vehicle_state"],
                shared["air_state"],
                *external_vision_preflight_items(vehicle),
                *(
                    shared[key]
                    for key in (
                        "arming_checks",
                        "manual_link",
                        "configuration",
                        "mission_modes",
                        "battery",
                        "storage",
                        "flight_recorder",
                        "control_owner",
                        "clock",
                        "operator_link",
                    )
                ),
            ]
        state.preflight = InspectionPreflight(
            ready=all(item.passed for item in items if item.hard_gate),
            items=items,
            advisory_acknowledgement_policy="informational",
        )
        return state

    def mission_scoped_preflight_items(
        items: list[InspectionPreflightItem],
        state: MissionDomainState,
        vehicle: VehicleDomainState,
    ) -> list[InspectionPreflightItem]:
        """The gates the selected mission needs.

        The payload, perception, overview and inspection-start items are
        evidence for missions that require those capabilities; for a mission
        that does not (the flight-basics missions) they stay advisory. A mode
        whose mission starts it on the ground needs the aircraft ready to arm
        instead of armed and airborne. PX4's arming checks gate only arming:
        an armed or airborne aircraft starts without them (a hold at the
        arming authority fails them in flight too).
        """
        required = mission_required_capabilities(state)
        armed_or_airborne = vehicle.armed is True or vehicle.in_air is True
        scoped = []
        for item in items:
            capability = PREFLIGHT_ITEM_CAPABILITIES.get(item.key)
            if capability is not None and capability not in required and item.hard_gate:
                item = item.model_copy(update={
                    "hard_gate": False,
                    "detail": "; ".join(filter(None, [
                        item.detail,
                        f"advisory: the selected mission does not require {capability}",
                    ])),
                })
            if item.key == "arming_checks" and armed_or_airborne and item.hard_gate:
                item = item.model_copy(update={
                    "hard_gate": False,
                    "detail": "; ".join(filter(None, [
                        item.detail,
                        "advisory: PX4 arming checks gate only a start from the ground",
                    ])),
                })
            scoped.append(item)
        if runtime_flight_gate.disarmed_ground_start(vehicle, state, state.latest.get("owned_mode")):
            scoped = [ready_to_arm_item(vehicle) if item.key == "air_state" else item for item in scoped]
        return scoped

    def ready_to_arm_item(vehicle: VehicleDomainState) -> InspectionPreflightItem:
        problems = [
            problem
            for ready, problem in (
                (
                    _telemetry_field_ready(vehicle, "armed", lambda value: value is False),
                    "not confirmed disarmed",
                ),
                (
                    _telemetry_field_ready(vehicle, "in_air", lambda value: value is False),
                    "not confirmed landed",
                ),
                (
                    _telemetry_field_ready(vehicle, "arming_checks_passed"),
                    arming_checks_failed_reason(vehicle),
                ),
            )
            if not ready
        ]
        return InspectionPreflightItem(
            key="ready_to_arm",
            label="Aircraft ready to arm",
            passed=not problems,
            source="PX4 fused safety state",
            detail=(
                "; ".join(problems)
                if problems
                else "disarmed and landed; PX4 arming checks passed"
            ),
        )

    def disarmed_mission_activation_allowed(
        mission: MissionDomainState, mode_key: str
    ) -> bool:
        """The selected mission lets this mode start disarmed, on the ground.

        On opti_track (lab missions), and on every profile for a mission that
        requires no payload, perception or overview (the flight-basics
        missions, e.g. field-cycle taking off by itself). The inspection and
        cable missions' modes never start disarmed from here.
        """
        if not runtime_capabilities.disarmed_mission_activation and mission_required_capabilities(
            mission, unknown=("unknown",)
        ):
            return False
        return runtime_mode_activation.allows_disarmed_activation(mission.specification, mode_key)

    def storage_detail(flight_data: FlightDataStatus | None) -> str:
        if flight_data is None:
            return f"free space unavailable: {runtime_flight_data.error() or 'no flight data status'}"
        free = flight_data.storage.free_bytes
        detail = f"{free} bytes free" if free is not None else "free space unavailable"
        warning = flight_data.storage.warning
        return f"{detail}: {warning}" if warning else detail

    def recording_healthy(flight_data: FlightDataStatus | None) -> bool:
        return (
            flight_data is not None
            and flight_data.recording.active
            and not flight_data.recording.error
        )

    def recording_detail(flight_data: FlightDataStatus | None) -> str:
        if flight_data is None:
            return f"flight data status unavailable: {runtime_flight_data.error() or 'not read yet'}"
        recording = flight_data.recording
        if recording.error:
            return recording.error
        if not recording.active:
            return "not recording"
        detail = f"recording {recording.bag_dir or 'the flight'}"
        if recording.topic_count is not None:
            detail += f" ({recording.topic_count} topics)"
        return detail

    def require_mission_activation_preflight() -> dict[str, object]:
        # Never while the log PX4 closed at the last cut still downloads.
        blocking = runtime_flight_data.px4_log_blocking_reason()
        if blocking is not None:
            raise RuntimeError(blocking)
        return require_inspection_preflight(effective_mission_state())

    def operation_domain_state() -> OperationDomainState:
        state = runtime_operation_status.state()
        try:
            active = runtime_custom_operations.status()
        except KeyError:
            try:
                latest_operation = runtime_custom_operations.latest()
            except KeyError:
                latest_operation = None
        else:
            latest_operation = active
        if latest_operation is not None:
            state.latest["runtime_operation"] = latest_operation.as_dict()
            if latest_operation.terminal:
                state.active_operation_id = None
                state.active_operation_type = None
                state.latest["operation_active"] = False
                state.latest["active_operation"] = ""
                state.latest["cancel_available"] = False
                if state.status == "custom_operation_active":
                    state.status = "custom_operation_idle"
            else:
                state.active_operation_id = latest_operation.operation_id
                state.active_operation_type = latest_operation.operation
                state.latest["operation_active"] = True
                state.latest["active_operation"] = latest_operation.operation
                state.latest["cancel_available"] = True
                state.status = "custom_operation_active"
        mode = px4_mode_label()
        if mode and mode != "custom_operation":
            state.latest["reported_operation_active"] = state.latest.get(
                "operation_active"
            )
            state.latest["operation_active"] = False
            state.latest["active_operation"] = ""
            state.latest["cancel_available"] = False
            state.latest["reconciled_from_px4_nav_state"] = mode
            state.active_operation_id = None
            state.active_operation_type = None
            if state.status == "custom_operation_active":
                state.status = "custom_operation_idle"
        elif mode == "custom_operation":
            state.latest["control_owner"] = "custom_operation"
        if runtime_custom_operations.events():
            state.latest["operation_events"] = [
                event.as_dict() for event in runtime_custom_operations.events()
            ]
        return state

    runtime_flight_gate = flight_gate or FlightCommandGate(
        vehicle_state_provider=runtime_px4_state,
        system_state_provider=effective_system_state,
        mission_state_provider=effective_mission_state,
        operation_state_provider=operation_domain_state,
        transition_tracker=runtime_transition_tracker,
        hold_reconciler=runtime_hold_reconciler,
        awareness_state_provider=runtime_drone_awareness.state,
        clock_state_provider=runtime_clock.state,
        disarmed_activation_provider=disarmed_mission_activation_allowed,
        other_arming_holds_provider=runtime_arming_holds.other_holds,
    )
    loop_holder: dict[str, asyncio.AbstractEventLoop | None] = {"loop": None}
    state_refresh_task: dict[str, asyncio.Task | None] = {"task": None}
    lifecycle_task: dict[str, asyncio.Task | None] = {"task": None}
    configuration_task: dict[str, asyncio.Task | None] = {"task": None}

    def operation_readiness() -> OperationReadinessContext:
        state = operation_domain_state()
        mission = effective_mission_state()
        return OperationReadinessContext(
            custom_operation_mode_registered=state.latest.get(
                "custom_operation_modes_registered"
            )
            is True,
            custom_operation_mode_active=state.latest.get("control_owner")
            == "custom_operation",
            mission_active=mission.latest.get("mission_active") is True
            or mission.mission_state == "active",
            active_operation_id=state.active_operation_id,
            available_frames=set(POSITION_FRAMES),
        )

    def operation_event_sink(event: OperationEvent) -> None:
        events = runtime_state_bus.snapshot.operation.latest.setdefault(
            "operation_events", []
        )
        events.append(event.as_dict())
        del events[:-50]
        if event.event_type in {"started", "feedback"}:
            result_status = "running"
        elif event.event_type == "rejected":
            result_status = "rejected"
        elif (
            event.event_type == "result"
            and (event.payload.get("result") or {}).get("success") is False
        ):
            result_status = "failed"
        else:
            result_status = "succeeded"
        result = CommandResultMessage(
            request_id=event.payload.get("request_id", event.operation_id),
            command_id=f"custom_operation.{event.operation}.{event.event_type}",
            status=result_status,
            action_id=event.operation_id,
            result=event.as_dict(),
        )
        loop = loop_holder.get("loop")
        if loop is not None and loop.is_running():
            asyncio.run_coroutine_threadsafe(
                runtime_state_bus.send_command_result(result), loop
            )
            operation_state = operation_domain_state()
            runtime_state_bus.snapshot.operation = operation_state
            asyncio.run_coroutine_threadsafe(
                runtime_state_bus.send_patch(
                    OperatorStatePatch(
                        domain=DomainName.OPERATION, state=operation_state
                    )
                ),
                loop,
            )

    runtime_custom_operations = (
        custom_operation_client
        or NonblockingCustomOperationClient(
            transport=custom_operation_transport
            or RosCustomOperationTransport(
                node_provider=lambda: runtime_ros_executor.node
            ),
            readiness_provider=operation_readiness,
            event_sink=operation_event_sink,
        )
    )
    def runtime_gripper_open_precheck() -> str | None:
        """Why Open is refused before the gripper node is asked (payload.gripper_open_precheck);
        the GUI's operator override goes past it."""
        return gripper_open_precheck(
            runtime_payload_status.gripper_inputs(),
            vehicle_safety_state(runtime_px4_state.state()),
        )

    runtime_payload_permission = PayloadPermissionGate(
        mission_state_provider=effective_mission_state,
        operation_state_provider=lambda: operation_domain_state(),
        profile_restriction=runtime_profile_policy.restriction(PAYLOAD_CONTROL),
    )
    runtime_perception_permission = OperationalPermissionGate(
        mission_state_provider=effective_mission_state,
        operation_state_provider=lambda: operation_domain_state(),
        profile_restriction=runtime_profile_policy.restriction(POWERLINE_PERCEPTION),
    )
    runtime_configuration = ConfigurationRuntimeController(
        adapter=configuration_adapter
        or RosConfigurationServerAdapter(
            node_provider=lambda: runtime_ros_executor.node
        ),
        permission_gate=ConfigurationPermissionGate(
            mission_state_provider=effective_mission_state,
            operation_state_provider=lambda: operation_domain_state(),
            vehicle_state_provider=lambda: runtime_px4_state.state(),
            profile=runtime_settings.profile,
        ),
    )

    def publish_configuration_revision(response) -> None:
        status_value = response.status
        event = event_log.append(
            OperatorEvent(
                event_id=f"configuration-{response.transaction_id}",
                source="runtime",
                category="configuration_revision",
                severity="info",
                message=f"configuration revision committed: {response.revision}",
                request_id=None,
                command_id=CommandId.CONFIGURATION_APPLY.value,
                domain=DomainName.CONFIGURATION,
                details={
                    "schema": "iii.configuration-revision-event/v1",
                    "session_id": response.session_id,
                    "transaction_id": response.transaction_id,
                    "revision": response.revision,
                    "journal_sequence": status_value.tuning_journal_sequence,
                    "journal_checksum": status_value.tuning_journal_checksum,
                },
            )
        )
        configuration_state = runtime_configuration.state()
        runtime_state_bus.snapshot.configuration = configuration_state
        published_configuration["key"] = configuration_change_key(configuration_state)
        loop = loop_holder.get("loop")
        if loop is not None and loop.is_running():
            _schedule_on_runtime_loop(runtime_state_bus.send_event(event))
            _schedule_on_runtime_loop(
                runtime_state_bus.send_patch(
                    OperatorStatePatch(
                        domain=DomainName.CONFIGURATION,
                        state=configuration_state,
                        patch_id=(
                            f"configuration-{response.session_id}-{response.revision}"
                        ),
                    )
                )
            )

    runtime_configuration.revision_sink = publish_configuration_revision

    def publish_configuration_state_patch() -> None:
        configuration_state = runtime_configuration.state()
        runtime_state_bus.snapshot.configuration = configuration_state
        published_configuration["key"] = configuration_change_key(configuration_state)
        loop = loop_holder.get("loop")
        if loop is not None and loop.is_running():
            _schedule_on_runtime_loop(
                runtime_state_bus.send_patch(
                    OperatorStatePatch(
                        domain=DomainName.CONFIGURATION,
                        state=configuration_state,
                        patch_id=f"configuration-state-{uuid.uuid4()}",
                    )
                )
            )

    runtime_configuration.state_sink = publish_configuration_state_patch

    def profile_action_gate(request: CommandRequest) -> CommandRejection | None:
        rejection = runtime_profile_policy.rejection(request)
        if rejection is not None:
            event_log.record_command_decision(
                command_id=request.command_id,
                request_id=request.request_id,
                accepted=False,
                reason=rejection.message,
                source=EventSource.RUNTIME,
                client_label=request.client_label,
                mutating=True,
            )
        return rejection

    class RuntimeLifecycleCommands:
        """III is in transition while a lifecycle command runs here."""

        def command_started(self, command_id: str) -> dict | None:
            del command_id
            runtime_lifecycle.command_started()
            return None

        def command_finished(self, command_id: str) -> None:
            del command_id
            runtime_lifecycle.command_finished()

    def runtime_status_extras() -> dict:
        # The daemon's flight data (open flight, PX4 logs, storage)
        # as last read: what `iii system status` shows beside III's state.
        extras: dict = {"iii_state": runtime_lifecycle.state()}
        flight_data = runtime_flight_data.raw()
        if flight_data is not None:
            extras["flight_data"] = flight_data
        try:
            # The Runtime's holds and whether they reach the authority.
            extras["runtime_arming_holds"] = runtime_arming_holds.state()
        except Exception as exc:  # never fail the status
            extras["runtime_arming_holds"] = {"reachable": False, "unreachable": str(exc)}
        return extras

    # Runtime lifecycle commands: the system daemon refuses the in-flight
    # ones for every entry point alike (arming audit D1); this API adds no
    # vehicle gate of its own.
    runtime_command_handlers = RuntimeCommandHandlers(
        daemon_client=runtime_system.daemon_client,
        event_log=event_log,
        configuration_controller=runtime_configuration,
        px4_baseline_rejection=runtime_px4_baseline.rejection_reason,
        lifecycle_listener=RuntimeLifecycleCommands(),
        status_extras=runtime_status_extras,
        arming_holds=runtime_arming_holds,
    )

    published_system: dict[str, object] = {"key": None}

    def publish_system_state(*, force: bool = False) -> None:
        state = effective_system_state()
        runtime_state_bus.snapshot.system = state
        # Every field but the read times. Keyed on booted/active/III state/log
        # session only, a change of daemon state, degraded reason, supervision
        # health or capabilities never reached the GUI.
        key = state.model_dump_json(exclude={"runtime_timestamp", "source_timestamp"})
        if not force and key == published_system["key"]:
            return
        published_system["key"] = key
        _schedule_on_runtime_loop(
            runtime_state_bus.send_patch(
                OperatorStatePatch(domain=DomainName.SYSTEM, state=state)
            )
        )

    def publish_lifecycle_operation(operation) -> None:
        """A new snapshot of the daemon's lifecycle operation: the GUI's system domain at once.

        Only the operation changes: no daemon status read per step (the
        once-a-second observation refreshes the rest).
        """
        current = runtime_state_bus.snapshot.system
        if not isinstance(current, SystemDomainState):
            return
        state = current.model_copy(update={"lifecycle_operation": operation})
        runtime_state_bus.snapshot.system = state
        published_system["key"] = state.model_dump_json(exclude={"runtime_timestamp", "source_timestamp"})
        _schedule_on_runtime_loop(
            runtime_state_bus.send_patch(
                OperatorStatePatch(domain=DomainName.SYSTEM, state=state)
            )
        )

    runtime_lifecycle_progress.on_change = publish_lifecycle_operation

    published_flight_data: dict[str, object] = {"key": None}

    def publish_flight_data_state(*, force: bool = False) -> FlightDataDomainState:
        state = runtime_flight_data.state()
        runtime_state_bus.snapshot.flight_data = state
        key = state.model_dump_json(exclude={"runtime_timestamp"})
        if force or key != published_flight_data["key"]:
            published_flight_data["key"] = key
            _schedule_on_runtime_loop(
                runtime_state_bus.send_patch(
                    OperatorStatePatch(domain=DomainName.FLIGHT_DATA, state=state)
                )
            )
        return state

    periodic_failures: dict[str, str] = {}

    def periodic_outcome(subject: str, exc: Exception | None) -> None:
        """Log a once-a-second task's failure once per text, and its recovery once."""
        if exc is None:
            if periodic_failures.pop(subject, None) is not None:
                LIFECYCLE_LOGGER.info("%s recovered", subject)
            return
        failure = f"{type(exc).__name__}: {exc}"
        if periodic_failures.get(subject) != failure:
            LIFECYCLE_LOGGER.warning("%s failed: %s; retrying every second", subject, failure)
        periodic_failures[subject] = failure

    def sync_arming_holds() -> None:
        """Once a second: the pre-arm gates' holds at the arming authority."""
        try:
            runtime_arming_holds.set_gate_holds(runtime_flight_gate.arming_hold_reasons())
            runtime_arming_holds.send_due()
        except Exception as exc:  # the next tick tries again
            periodic_outcome("arming hold update", exc)
            return
        periodic_outcome("arming hold update", None)

    @sharing_one_mission_state
    def observe_iii_lifecycle() -> None:
        """Once a second: III's state, the daemon's flight data, the arming holds."""
        sync_arming_holds()
        try:
            runtime_lifecycle.observe(shared_runtime_system_status())
            runtime_flight_data.refresh()
            observed_log_session["session"] = active_log_session()
            publish_system_state()
            publish_flight_data_state()
        except Exception as exc:  # the next tick tries again
            periodic_outcome("III lifecycle observation", exc)
            return
        periodic_outcome("III lifecycle observation", None)

    dispatcher = dispatch_registry or DispatchRegistry.empty()
    if dispatch_registry is None:
        # Every action entry point (browser and CLI) passes this allowlist.
        dispatcher.action_gate = profile_action_gate
        runtime_command_handlers.register(dispatcher)
        register_px4_command_handlers(
            dispatcher,
            adapter=runtime_px4_adapter,
            event_log=event_log,
            vehicle_state_provider=runtime_px4_state,
            command_gate=runtime_flight_gate,
            transition_tracker=runtime_transition_tracker,
            hold_reconciler=runtime_hold_reconciler,
            # HIL waits 60 seconds after contact before auto-disarm, so its
            # landing confirmation must also allow time for the descent.
            landing_timeout_seconds=180.0 if runtime_settings.profile == "hil" else 60.0,
        )
        register_flight_mode_command_handlers(
            dispatcher,
            gate=runtime_flight_gate,
            transition_tracker=runtime_transition_tracker,
            event_log=event_log,
            mode_adapter=control_mode_adapter
            or Px4NavStateModeAdapter(
                node_provider=lambda: runtime_ros_executor.node,
                mission_mode_id_provider=runtime_mission_status.mode_id,
                custom_operation_mode_id_provider=runtime_operation_status.mode_id,
                target_system=runtime_settings.px4_system_id,
            ),
            mission_activation_precondition=require_mission_activation_preflight,
            hold_reconciler=runtime_hold_reconciler,
        )
        register_custom_operation_command_handlers(
            dispatcher,
            client=runtime_custom_operations,
            event_log=event_log,
        )
        register_mission_intent_command_handlers(
            dispatcher,
            mission_state_provider=effective_mission_state,
            service=mission_intent_service
            or RosMissionIntentServiceAdapter(
                node_provider=lambda: runtime_ros_executor.node
            ),
            event_log=event_log,
        )
        register_mission_catalog_command_handlers(
            dispatcher,
            service=runtime_mission_catalog_service,
            status_provider=effective_mission_state,
            selection_gate=MissionCatalogSelectionGate(
                profile=runtime_settings.profile or "unknown",
                mission_state_provider=effective_mission_state,
                operation_state_provider=operation_domain_state,
                vehicle_state_provider=runtime_px4_state.state,
            ),
            event_log=event_log,
            capability_reasons=getattr(runtime_supervision_health, "capability_reasons_in", None),
            on_selected=getattr(runtime_mission_status, "note_selection", None),
        )
        register_opti_track_calibration_command_handlers(
            dispatcher,
            service=runtime_opti_track_calibration_service,
            monitor=runtime_opti_track_calibration,
            event_log=event_log,
            profile=runtime_settings.profile,
            mutation_gate=runtime_mutation_gate,
            arming_holds=runtime_arming_holds,
        )
        register_payload_command_handlers(
            dispatcher,
            status_cache=runtime_payload_status,
            permission_gate=runtime_payload_permission,
            gripper_service=gripper_service
            or RosGripperServiceAdapter(
                node_provider=lambda: runtime_ros_executor.node
            ),
            event_log=event_log,
            open_precheck=runtime_gripper_open_precheck,
        )
        register_perception_command_handlers(
            dispatcher,
            status_cache=runtime_perception_status,
            permission_gate=runtime_perception_permission,
            pl_mapper_service=pl_mapper_service
            or RosPLMapperServiceAdapter(
                node_provider=lambda: runtime_ros_executor.node
            ),
            overview_service=powerline_overview_service
            or RosPowerlineOverviewServiceAdapter(
                node_provider=lambda: runtime_ros_executor.node
            ),
            pylon_service=pylon_overview_service
            or RosPylonOverviewServiceAdapter(
                node_provider=lambda: runtime_ros_executor.node
            ),
            event_log=event_log,
            flight_id_provider=runtime_flight_data.open_flight_id,
            vehicle_position_provider=lambda: runtime_map.vehicle_position_text(),
        )
        register_flight_data_command_handlers(
            dispatcher,
            monitor=runtime_flight_data,
            event_log=event_log,
        )
        register_configuration_command_handlers(
            dispatcher,
            controller=runtime_configuration,
            event_log=event_log,
        )
    app = FastAPI(
        title="III Runtime API",
        version="v2alpha1",
        description="Network-facing runtime/operator API for III-Drone GUI v2 and remote CLI.",
    )
    # Who asked: each request's requester for its decisions and daemon requests.
    app.add_middleware(requesters.RequesterMiddleware)
    app.state.runtime_session_logs = runtime_session_logs
    # The once-a-second III lifecycle look (also run by tests) and its parts.
    app.state.observe_iii_lifecycle = observe_iii_lifecycle
    app.state.iii_lifecycle = runtime_lifecycle
    app.state.flight_data = runtime_flight_data
    app.state.lifecycle_progress = runtime_lifecycle_progress

    @app.exception_handler(ConfigurationServerUnavailable)
    async def configuration_server_unavailable(
        request: Request, exc: ConfigurationServerUnavailable
    ) -> JSONResponse:
        # A client polling while the runtime is stopped or starting gets a
        # plain 503 instead of a 500 with a logged traceback (2026-11-30).
        del request
        return JSONResponse(
            status_code=status.HTTP_503_SERVICE_UNAVAILABLE,
            content={"detail": str(exc)},
        )

    @app.on_event("startup")
    async def start_runtime_services() -> None:
        loop_holder["loop"] = asyncio.get_running_loop()
        runtime_ros_executor.start(
            [
                runtime_supervision_health.subscribe,
                runtime_mission_status.subscribe,
                runtime_operation_status.subscribe,
                runtime_payload_status.subscribe,
                runtime_perception_status.subscribe,
                runtime_map.subscribe,
                runtime_px4_ros_state.subscribe,
                runtime_external_vision.subscribe,
                runtime_opti_track_calibration.subscribe,
                runtime_hil_charge_relay.subscribe,
                runtime_hil_battery_status_relay.subscribe,
                runtime_drone_awareness.subscribe,
                runtime_arming_holds.subscribe,
            ]
        )
        await runtime_px4_adapter.start()
        state_refresh_task["task"] = asyncio.create_task(
            periodic_vehicle_control_refresh()
        )
        lifecycle_task["task"] = asyncio.create_task(
            run_blocking_refresh_periodically(observe_iii_lifecycle, interval_seconds=1.0)
        )
        # Its own thread: a long poll of the daemon, a step at a time.
        runtime_lifecycle_progress.start()
        # Its own task: an absent configuration server costs a service
        # discovery timeout, which must not delay the vehicle state.
        configuration_task["task"] = asyncio.create_task(
            run_blocking_refresh_periodically(
                publish_configuration_state,
                interval_seconds=CONFIGURATION_REFRESH_SECONDS,
            )
        )
        if runtime_mdns_advertiser is not None:
            await asyncio.to_thread(runtime_mdns_advertiser.start)

    @app.on_event("shutdown")
    async def stop_runtime_services() -> None:
        try:
            if runtime_mdns_advertiser is not None:
                await asyncio.to_thread(runtime_mdns_advertiser.stop)
        finally:
            try:
                await runtime_px4_adapter.stop()
            finally:
                for holder in (state_refresh_task, lifecycle_task, configuration_task):
                    task = holder.get("task")
                    if task is not None:
                        task.cancel()
                        try:
                            await task
                        except asyncio.CancelledError:  # silent: cancelled on purpose
                            pass
                try:
                    runtime_lifecycle_progress.stop()
                    runtime_ros_executor.stop()
                finally:
                    if runtime_session_logs is not None:
                        runtime_session_logs.close()

    def require_browser_session() -> SessionMetadata:
        now = datetime.now(timezone.utc)
        return SessionMetadata(
            session_token="developer-access",
            acquired_at=now,
            last_heartbeat_at=now,
            client_label="developer",
        )

    def simulation_domain_state(result: dict) -> SimulationDomainState:
        status_payload = result.get("status") or {}
        return SimulationDomainState(
            source_label="simulation_tools",
            freshness="fresh" if result.get("enabled") else "unknown",
            source_availability="available" if result.get("enabled") else "unavailable",
            degraded_reason=result.get("disabled_reason"),
            latest=result,
            profile=result.get("profile") or "unknown",
            px4_gazebo_status=status_payload.get("px4_gazebo", "unknown"),
        )

    def simulation_response(result: dict) -> dict:
        state = simulation_domain_state(result)
        runtime_state_bus.snapshot.simulation = state
        return {"simulation": state.model_dump(mode="json"), "result": result}

    def map_domain_state(state: MapState) -> GenericDomainState:
        return GenericDomainState(
            source_label=state.source_label,
            source_timestamp=state.source_timestamp,
            freshness=state.freshness,
            source_availability=state.source_availability,
            degraded_reason=state.degraded_reason,
            error_reason=state.error_reason,
            value=state.model_dump(mode="json"),
        )

    @sharing_one_mission_state
    def hydrate_state_snapshot() -> None:
        system_state = effective_system_state()
        runtime_mission_status.set_system_running(
            bool(system_state.booted and system_state.active)
        )
        runtime_state_bus.snapshot.system = system_state
        runtime_state_bus.snapshot.vehicle = vehicle_state_with_awareness()
        runtime_state_bus.snapshot.control = control_state_with_awareness()
        runtime_state_bus.snapshot.mission = effective_mission_state()
        runtime_state_bus.snapshot.operation = operation_domain_state()
        runtime_state_bus.snapshot.payload = runtime_payload_status.state(
            permission=runtime_payload_permission.gripper_permission()
        )
        runtime_state_bus.snapshot.perception = (
            runtime_perception_status.perception_state(
                permission=runtime_perception_permission.mutating_permission(
                    "perception"
                )
            )
        )
        runtime_state_bus.snapshot.powerline = (
            runtime_perception_status.powerline_state(
                permission=runtime_perception_permission.mutating_permission(
                    "perception"
                )
            )
        )
        runtime_state_bus.snapshot.map = map_domain_state(runtime_map.state(force=True))
        runtime_state_bus.snapshot.flight_data = runtime_flight_data.state()
        runtime_state_bus.snapshot.configuration = runtime_configuration.state()

    def control_state_with_awareness() -> ControlDomainState:
        state = runtime_flight_gate.control_state()
        mission = runtime_mission_status.state()
        operation = operation_domain_state()
        vehicle = runtime_px4_state.state()
        nav = str(vehicle.nav_state or vehicle.flight_mode or "unknown").lower()
        mission_active = (
            mission.latest.get("mission_active") is True
            or mission.mission_state == "active"
            or nav == "mission"
        )
        operation_active = (
            operation.latest.get("operation_active") is True
            or bool(operation.active_operation_id)
            or nav == "custom_operation"
        )
        if state.owner not in {"transitioning", "stopping", "degraded_conflict"}:
            if mission_active:
                state.owner = "mission"
                state.active_setpoint_owner = "mission_executor"
            elif operation_active:
                state.owner = "custom_operation"
                state.active_setpoint_owner = "custom_operation_executor"
            elif nav in {"hold", "position", "manual"}:
                state.owner = f"px4_{nav}"
                state.active_setpoint_owner = "px4"
            else:
                state.owner = (
                    "px4" if vehicle.source_availability == "available" else "unknown"
                )
                state.active_setpoint_owner = "px4" if state.owner == "px4" else None
        state.latest["authority"] = {
            "owner": state.owner,
            "manual_takeover_ready": vehicle.source_availability == "available"
            and vehicle.freshness == "fresh",
            "manual_takeover_paths": [
                "RC mode switch",
                "QGroundControl Hold/Position",
                "PX4 failsafe",
            ],
            "automatic_reactivation": False,
            "field_flight_controls": "RC/QGroundControl",
            "gui_flight_controls": "engineering/simulation",
        }
        state.latest["combined_drone_awareness"] = (
            runtime_drone_awareness.state().as_dict()
        )
        return state

    async def periodic_vehicle_control_refresh() -> None:
        await run_blocking_refresh_periodically(
            publish_vehicle_control_refresh,
            interval_seconds=0.5,
        )

    @sharing_one_mission_state
    def publish_vehicle_control_command_refresh() -> (
        tuple[VehicleDomainState, ControlDomainState]
    ):
        vehicle_state = vehicle_state_with_awareness()
        control_state = control_state_with_awareness()
        terminal_transition = runtime_transition_tracker.consume_terminal()
        runtime_state_bus.snapshot.vehicle = vehicle_state
        runtime_state_bus.snapshot.control = control_state
        loop = loop_holder.get("loop")
        if loop is None or not loop.is_running():
            return vehicle_state, control_state
        if terminal_transition is not None:
            terminal_status = {
                "active": "succeeded",
                "terminated": "succeeded",
                "succeeded": "succeeded",
                "timed_out": "failed",
                "rejected": "rejected",
                "cancelled": "cancelled",
            }.get(terminal_transition.status, "failed")
            terminal_result = CommandResultMessage(
                request_id=terminal_transition.request_id,
                command_id=terminal_transition.command_id,
                status=terminal_status,
                result={"transition": terminal_transition.as_dict()},
            )
            terminal_event = event_log.record_command_result(terminal_result)
            _schedule_on_runtime_loop(
                runtime_state_bus.send_command_result(terminal_result)
            )
            _schedule_on_runtime_loop(runtime_state_bus.send_event(terminal_event))
        _schedule_on_runtime_loop(
            runtime_state_bus.send_patch(
                OperatorStatePatch(domain=DomainName.VEHICLE, state=vehicle_state)
            )
        )
        _schedule_on_runtime_loop(
            runtime_state_bus.send_patch(
                OperatorStatePatch(domain=DomainName.CONTROL, state=control_state)
            )
        )
        return vehicle_state, control_state

    @sharing_one_mission_state
    def publish_fast_vehicle_control_refresh() -> None:
        """Publish post-command flight state without querying slower mission/map domains."""
        vehicle_state = vehicle_state_with_awareness()
        previous_permissions = dict(
            runtime_state_bus.snapshot.control.latest.get("command_permissions", {})
        )
        for command_id in (
            CommandId.PX4_ARM.value,
            CommandId.PX4_TAKEOFF.value,
            CommandId.PX4_LAND.value,
            CommandId.PX4_HOLD.value,
        ):
            previous_permissions[command_id] = runtime_flight_gate.disabled_reasons(
                command_id
            )
        control_state = runtime_transition_tracker.control_state(
            command_permissions=previous_permissions
        )
        nav = str(
            vehicle_state.nav_state or vehicle_state.flight_mode or "unknown"
        ).lower()
        if control_state.owner not in {
            "transitioning",
            "stopping",
            "degraded_conflict",
        }:
            control_state.owner = (
                f"px4_{nav}" if nav in {"hold", "position", "manual"} else "px4"
            )
            control_state.active_setpoint_owner = "px4"
        control_state.latest["authority"] = {
            "owner": control_state.owner,
            "manual_takeover_ready": (
                vehicle_state.source_availability == "available"
                and vehicle_state.freshness == "fresh"
            ),
            "manual_takeover_paths": [
                "RC mode switch",
                "QGroundControl Hold/Position",
                "PX4 failsafe",
            ],
            "automatic_reactivation": False,
            "field_flight_controls": "RC/QGroundControl",
            "gui_flight_controls": "engineering/simulation",
        }
        control_state.latest["combined_drone_awareness"] = (
            runtime_drone_awareness.state().as_dict()
        )
        runtime_state_bus.snapshot.vehicle = vehicle_state
        runtime_state_bus.snapshot.control = control_state
        _schedule_on_runtime_loop(
            runtime_state_bus.send_patch(
                OperatorStatePatch(domain=DomainName.VEHICLE, state=vehicle_state)
            )
        )
        _schedule_on_runtime_loop(
            runtime_state_bus.send_patch(
                OperatorStatePatch(domain=DomainName.CONTROL, state=control_state)
            )
        )

    live_state_failures: dict[str, str] = {}

    def live_domain_state(name: str, build):
        """One live domain's state this tick, or None when building it fails.

        A failing domain skips only itself: the domains after it in the
        refresh still reach the GUI. A repeated failure is logged once, and
        its recovery once.
        """
        try:
            state = build()
        except Exception as exc:  # the next tick tries again
            failure = f"{type(exc).__name__}: {exc}"
            if live_state_failures.get(name) != failure:
                LIVE_STATE_LOGGER.warning(
                    "Live %s state failed: %s", name, failure, exc_info=exc
                )
            live_state_failures[name] = failure
            return None
        if live_state_failures.pop(name, None) is not None:
            LIVE_STATE_LOGGER.info("Live %s state recovered", name)
        return state

    def payload_domain_state() -> PayloadDomainState:
        return runtime_payload_status.state(
            permission=runtime_payload_permission.gripper_permission()
        )

    @sharing_one_mission_state
    def publish_vehicle_control_refresh() -> None:
        """Every live domain's state, twice a second, to the GUI."""
        live_domain_state("vehicle/control", publish_vehicle_control_command_refresh)
        builders = (
            (DomainName.MISSION, effective_mission_state),
            (DomainName.OPERATION, operation_domain_state),
            (
                DomainName.PERCEPTION,
                lambda: runtime_perception_status.perception_state(
                    permission=runtime_perception_permission.mutating_permission(
                        "perception"
                    )
                ),
            ),
            (
                DomainName.POWERLINE,
                lambda: runtime_perception_status.powerline_state(
                    permission=runtime_perception_permission.mutating_permission(
                        "perception"
                    )
                ),
            ),
            (
                DomainName.MAP,
                lambda: map_domain_state(runtime_map.state(force=True)),
            ),
            # The gripper and charger had no live patch: the GUI showed the
            # connect-time snapshot (gripper open, 0 W) while the board
            # reported closed and charging, until a page reload (2026-12-04).
            (DomainName.PAYLOAD, payload_domain_state),
        )
        patches: list[OperatorStatePatch] = []
        for domain, build in builders:
            state = live_domain_state(domain.value, build)
            if state is None:
                continue
            setattr(runtime_state_bus.snapshot, domain.value, state)
            patches.append(OperatorStatePatch(domain=domain, state=state))
        loop = loop_holder.get("loop")
        if loop is None or not loop.is_running():
            return
        for patch in patches:
            _schedule_on_runtime_loop(runtime_state_bus.send_patch(patch))

    published_configuration: dict[str, object] = {"key": None}

    def configuration_change_key(state: ConfigurationDomainState) -> str:
        # Not the manifest's reload time: it changes every 15 s on its own.
        return state.model_dump_json(
            exclude={
                "runtime_timestamp": True,
                "source_timestamp": True,
                "latest": {"manifest": {"generated_at"}},
            }
        )

    @sharing_one_mission_state
    def publish_configuration_state(*, force: bool = False) -> None:
        """The configuration domain to the GUI when it changed.

        A write through this API publishes at once. This also delivers what
        changes without one: the configuration server coming up or going
        away with III, and the write permissions following the mission,
        operation and vehicle state. Without it the GUI kept the connect-time
        state until a page reload. Only a change is sent (~170 kB).
        """
        state = runtime_configuration.state()
        runtime_state_bus.snapshot.configuration = state
        key = configuration_change_key(state)
        if not force and key == published_configuration["key"]:
            return
        published_configuration["key"] = key
        _schedule_on_runtime_loop(
            runtime_state_bus.send_patch(
                OperatorStatePatch(
                    domain=DomainName.CONFIGURATION,
                    state=state,
                    patch_id=f"configuration-state-{uuid.uuid4()}",
                )
            )
        )

    def _schedule_on_runtime_loop(awaitable) -> None:
        loop = loop_holder.get("loop")
        if loop is None or not loop.is_running():
            # Callers construct coroutine objects before handing them to this
            # helper.  A TestClient used without its lifespan (and an API that
            # is already shutting down) has no runtime loop, so explicitly
            # close the coroutine instead of leaking it and emitting a
            # RuntimeWarning during garbage collection.
            close = getattr(awaitable, "close", None)
            if close is not None:
                close()
            return
        try:
            running_loop = asyncio.get_running_loop()
        except RuntimeError:
            running_loop = None
        if running_loop is loop:
            loop.create_task(awaitable)
        else:
            asyncio.run_coroutine_threadsafe(awaitable, loop)

    @app.get("/identity", response_model=ApiIdentity)
    def identity() -> ApiIdentity:
        return _identity(runtime_settings)

    @app.get("/health")
    def health() -> dict:
        health = {"api": "up"}
        # Whether this process still runs the setup and code a restart would
        # give it (main() takes the fingerprint; docs: "Setup drift").
        setup_drift = getattr(app.state, "setup_drift", None)
        if callable(setup_drift):
            health["setup_drift"] = setup_drift()
        return health

    @app.get("/runtime/status")
    def runtime_status(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return runtime_system.status().as_dict()

    @app.get("/system/health", response_model=SystemDomainState)
    def system_health(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> SystemDomainState:
        del session_metadata
        state = effective_system_state()
        runtime_mission_status.set_system_running(bool(state.booted and state.active))
        runtime_state_bus.snapshot.system = state
        return state

    @app.get("/subsystems/health")
    def subsystem_health(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        rows = runtime_supervision_health.subsystem_health()
        by_id = {row["subsystem_id"]: row for row in rows}
        runtime_state_bus.snapshot.perception.latest["health"] = by_id.get(
            "perception", {}
        )
        runtime_state_bus.snapshot.control.latest["health"] = by_id.get("control", {})
        runtime_state_bus.snapshot.mission.latest["health"] = by_id.get("mission", {})
        runtime_state_bus.snapshot.payload.latest["health"] = by_id.get("payload", {})
        runtime_state_bus.snapshot.configuration.latest["health"] = by_id.get(
            "configuration", {}
        )
        runtime_state_bus.snapshot.system.latest["supervision_health"] = by_id.get(
            "supervision", {}
        )
        return {"subsystems": rows}

    @app.get("/mission/status", response_model=MissionDomainState)
    def mission_status_endpoint(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> MissionDomainState:
        del session_metadata
        state = effective_mission_state()
        runtime_state_bus.snapshot.mission = state
        return state

    @app.get("/operations/status", response_model=OperationDomainState)
    def operations_status(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> OperationDomainState:
        del session_metadata
        state = operation_domain_state()
        runtime_state_bus.snapshot.operation = state
        return state

    @app.get("/payload/status", response_model=PayloadDomainState)
    def payload_status_endpoint(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> PayloadDomainState:
        del session_metadata
        state = runtime_payload_status.state(
            permission=runtime_payload_permission.gripper_permission()
        )
        runtime_state_bus.snapshot.payload = state
        return state

    @app.get("/perception/status", response_model=PerceptionDomainState)
    def perception_status_endpoint(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> PerceptionDomainState:
        del session_metadata
        state = runtime_perception_status.perception_state(
            permission=runtime_perception_permission.mutating_permission("perception")
        )
        runtime_state_bus.snapshot.perception = state
        return state

    @app.get("/powerline/status", response_model=PowerlineDomainState)
    def powerline_status_endpoint(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> PowerlineDomainState:
        del session_metadata
        state = runtime_perception_status.powerline_state(
            permission=runtime_perception_permission.mutating_permission("perception")
        )
        runtime_state_bus.snapshot.powerline = state
        return state

    @app.get("/flight-data/status", response_model=FlightDataDomainState)
    def flight_data_status(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> FlightDataDomainState:
        del session_metadata
        runtime_flight_data.refresh()
        return publish_flight_data_state()

    @app.get("/flight-data/flights")
    def flight_data_flights(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return {
            "flights": [
                flight.model_dump(mode="json")
                for flight in runtime_flight_data.state().flights
            ]
        }

    @app.get("/flight-data/flights/{flight_id}/timeline", response_model=FlightTimeline)
    def flight_data_timeline(
        flight_id: str,
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> FlightTimeline:
        del session_metadata
        if not valid_flight_id(flight_id):
            raise HTTPException(
                status_code=status.HTTP_400_BAD_REQUEST,
                detail=f"not a flight id: {flight_id}",
            )
        timeline = runtime_flight_data.timeline(flight_id)
        if timeline is None:
            raise HTTPException(
                status_code=status.HTTP_404_NOT_FOUND,
                detail=f"no flight {flight_id} on this runtime host",
            )
        return timeline

    @app.get("/configuration/manifest")
    def configuration_manifest(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ):
        del session_metadata
        manifest = runtime_configuration.manifest()
        runtime_state_bus.snapshot.configuration = runtime_configuration.state()
        return manifest

    @app.get("/configuration/status")
    def configuration_status(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ):
        del session_metadata
        state = runtime_configuration.state()
        runtime_state_bus.snapshot.configuration = state
        return state

    # Configuration writes go through the command dispatcher
    # (configuration.apply, configuration.snapshot.load: the GUI and
    # /cli/commands). The configuration server holds arming around every
    # write itself (arming audit D2), whoever calls it.

    @app.get("/configuration/snapshots")
    def configuration_snapshots(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return {
            "snapshots": [
                snapshot.model_dump(mode="json")
                for snapshot in runtime_configuration.list_snapshots()
            ]
        }

    @app.post("/configuration/snapshots/save")
    def configuration_snapshot_save(
        request: SnapshotSaveRequest,
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ):
        del session_metadata
        response = runtime_configuration.save_snapshot(request)
        runtime_state_bus.snapshot.configuration = runtime_configuration.state()
        return response

    @app.get("/configuration/snapshots/{snapshot_id:path}/download")
    def configuration_snapshot_download(
        snapshot_id: str,
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return runtime_configuration.download_snapshot(
            SnapshotDownloadRequest(snapshot_id=snapshot_id)
        )

    def configuration_journal_batch(
        *,
        session_id: str | None,
        after_sequence: int,
        limit: int,
        expected_profile: str,
    ) -> dict:
        manifest = runtime_configuration.manifest()
        actual_profile = manifest.status.tuning_runtime_profile
        if actual_profile != expected_profile:
            raise HTTPException(
                status_code=status.HTTP_409_CONFLICT,
                detail=(
                    "configuration journal profile mismatch: expected "
                    f"{expected_profile}, target reports {actual_profile}"
                ),
            )
        return runtime_configuration.journal(
            session_id=session_id,
            after_sequence=after_sequence,
            limit=limit,
        )

    @app.get("/configuration/journal")
    def configuration_journal(
        expected_profile: str,
        session_id: str | None = None,
        after_sequence: int = 0,
        limit: int = 250,
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return configuration_journal_batch(
            session_id=session_id,
            after_sequence=after_sequence,
            limit=limit,
            expected_profile=expected_profile,
        )

    @app.post("/configuration/mirror/ack")
    def configuration_mirror_acknowledge(
        acknowledgement: dict,
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        acknowledged = runtime_configuration.acknowledge_mirror(acknowledgement)
        state_value = runtime_configuration.state()
        runtime_state_bus.snapshot.configuration = state_value
        loop = loop_holder.get("loop")
        if loop is not None and loop.is_running():
            _schedule_on_runtime_loop(
                runtime_state_bus.send_patch(
                    OperatorStatePatch(
                        domain=DomainName.CONFIGURATION,
                        state=state_value,
                        patch_id=(
                            f"configuration-mirror-{acknowledged.tuning_session_id}-"
                            f"{acknowledged.mirror_ack_sequence}"
                        ),
                    )
                )
            )
        return {"acknowledged": True, "status": acknowledged.model_dump(mode="json")}

    @app.get("/cli/configuration/journal")
    def cli_configuration_journal(
        expected_profile: str,
        session_id: str | None = None,
        after_sequence: int = 0,
        limit: int = 250,
    ) -> dict:
        return configuration_journal_batch(
            session_id=session_id,
            after_sequence=after_sequence,
            limit=limit,
            expected_profile=expected_profile,
        )

    @app.get("/cli/configuration/state")
    def cli_configuration_state() -> dict:
        manifest = runtime_configuration.manifest()
        state_value = runtime_configuration.state()
        runtime_state_bus.snapshot.configuration = state_value
        return {
            "status": state_value.model_dump(mode="json"),
            "manifest": manifest.model_dump(mode="json"),
        }

    @app.get("/cli/configuration/living-set")
    def cli_configuration_living_set(
        runtime_profile: str | None = None, reference: str | None = None
    ) -> dict:
        """A runtime profile's living parameter set, read from this host's disk.

        Read-only. Without ``reference`` the profile's active set; without
        ``runtime_profile`` this host's profile. Works for a profile the
        configuration server does not run and while the system is stopped
        (``iii config diff --against profile:<other>``, ``iii config adopt``).
        """

        try:
            living = read_living_set(runtime_profile, reference)
        except LivingSetMissing as exc:
            raise HTTPException(status_code=status.HTTP_404_NOT_FOUND, detail=str(exc)) from None
        except LivingSetError as exc:
            raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail=str(exc)) from None
        return living.model_dump(mode="json")

    # The CLI's lease holds: deploy, provision, the config sync file write
    # (arming audit D4).
    register_arming_hold_route(app, arming_holds=runtime_arming_holds, event_log=event_log)

    # iii config sync --mode defaults through the configuration server.
    register_configuration_sync_route(
        app,
        controller=runtime_configuration,
        profile=runtime_settings.profile,
        vehicle_state=lambda: vehicle_safety_state(runtime_px4_state.state()),
        event_log=event_log,
    )

    @app.post("/cli/configuration/mirror/ack")
    def cli_configuration_mirror_acknowledge(
        acknowledgement: dict,
    ) -> dict:
        acknowledged = runtime_configuration.acknowledge_mirror(acknowledgement)
        state_value = runtime_configuration.state()
        runtime_state_bus.snapshot.configuration = state_value
        publish_configuration_state_patch()
        return {
            "acknowledged": True,
            "status": acknowledged.model_dump(mode="json"),
        }

    @app.post("/configuration/snapshots/default")
    def configuration_snapshot_set_default(
        request: SnapshotSetDefaultRequest,
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ):
        del session_metadata
        response = runtime_configuration.set_default_snapshot(request)
        runtime_state_bus.snapshot.configuration = runtime_configuration.state()
        return response

    @app.get("/px4/status", response_model=VehicleDomainState)
    def px4_status(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> VehicleDomainState:
        del session_metadata
        state = vehicle_state_with_awareness()
        runtime_state_bus.snapshot.vehicle = state
        return state

    @app.get("/vehicle/status", response_model=VehicleDomainState)
    def vehicle_status(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> VehicleDomainState:
        del session_metadata
        state = vehicle_state_with_awareness()
        runtime_state_bus.snapshot.vehicle = state
        return state

    @app.get("/clock/status")
    def clock_status(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        """Onboard chrony settledness, as the arming and mission gates judge it."""
        del session_metadata
        return runtime_clock.state().as_dict()

    @app.get("/control/status", response_model=ControlDomainState)
    def control_status(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> ControlDomainState:
        del session_metadata
        state = control_state_with_awareness()
        runtime_state_bus.snapshot.control = state
        return state

    @app.get("/map/state", response_model=MapState)
    def map_state(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> MapState:
        del session_metadata
        state = runtime_map.state(force=True)
        runtime_state_bus.snapshot.map = map_domain_state(state)
        return state

    @app.get("/simulation/status")
    def simulation_status(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return simulation_response(runtime_simulation.status().as_dict())

    @app.post("/simulation/backend/start")
    def simulation_backend_start(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return simulation_response(runtime_simulation.start_backend().as_dict())

    @app.post("/simulation/backend/stop")
    def simulation_backend_stop(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return simulation_response(runtime_simulation.stop_backend().as_dict())

    @app.post("/session/login", response_model=LoginResponse)
    def login(request: LoginRequest, http_request: Request) -> LoginResponse:
        del request, http_request
        return LoginResponse(session_token="developer-access")

    @app.post("/session/logout")
    def logout(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict[str, bool]:
        del session_metadata
        return {"released": True}

    @app.get("/session", response_model=SessionResponse)
    def session(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> SessionResponse:
        return SessionResponse.from_metadata(session_metadata, runtime_settings)

    @app.post("/session/heartbeat", response_model=SessionResponse)
    def heartbeat(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> SessionResponse:
        return SessionResponse.from_metadata(session_metadata, runtime_settings)

    @app.post("/commands/actions/start", response_model=ActionStartResponse)
    def start_action(
        request: CommandRequest,
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> ActionStartResponse:
        del session_metadata
        response, result = dispatcher.start_action(request)
        if result is not None:
            # The full action lifecycle is streamed by concrete handlers later;
            # this immediate accepted marker keeps the boundary contract wired.
            try:
                asyncio.get_running_loop().create_task(
                    runtime_state_bus.send_command_result(result)
                )
            except RuntimeError:
                loop = loop_holder.get("loop")
                if loop is not None and loop.is_running():
                    asyncio.run_coroutine_threadsafe(
                        runtime_state_bus.send_command_result(result), loop
                    )
        # Do not synchronously rebuild all operator domains here. Some live ROS
        # reads have multi-second timeouts; delaying an Arm response can consume
        # PX4's complete preflight auto-disarm window. The 0.5 s refresh task
        # publishes authoritative vehicle/control state and terminal results.
        if response.accepted:
            _schedule_on_runtime_loop(
                asyncio.to_thread(publish_fast_vehicle_control_refresh)
            )
        return response

    @app.post("/commands/services/call", response_model=ServiceCallResponse)
    def call_service(
        request: ServiceCallRequest,
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> ServiceCallResponse:
        del session_metadata
        return dispatcher.call_service(request)

    @app.get("/commands/handlers")
    def command_handlers(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return dispatcher.metadata()

    @app.get("/cli/readiness", response_model=CommandResponse)
    def cli_readiness() -> CommandResponse:
        return CommandResponse(
            request_id="cli-readiness",
            command_id="runtime.status",
            accepted=True,
            result={"api": "up"},
        )

    @app.get("/cli/vehicle/status", response_model=VehicleDomainState)
    def cli_vehicle_status() -> VehicleDomainState:
        """Expose read-only flight-safety state to CLI automation."""

        state = vehicle_state_with_awareness()
        runtime_state_bus.snapshot.vehicle = state
        return state

    @app.get("/cli/flight-data/status")
    def cli_flight_data_status() -> dict:
        """The system daemon's flight data object as-is, for CLI gates.

        The CLI refuses ``iii deploy dev``, ``iii deploy missions``, ``iii
        host provision`` and ``iii px4 param-baseline`` while
        ``px4_log.blocking`` is true, and ``iii flight-data pull`` follows
        its PX4 log download here. ``{"available": false, "error": ...}``
        when the daemon does not answer.
        """

        return runtime_flight_data.cli_status()

    @app.post("/cli/flight-data/px4-download")
    def cli_flight_data_px4_download(body: dict = Body(default_factory=dict)) -> dict:
        """Ask the system daemon to download PX4 logs still on PX4 (``iii flight-data pull``).

        Body: ``{"flights": [<flight id>, ...]}`` or ``{"all": true}``, and
        ``"px4_logs": [<selector>, ...]`` to name PX4 logs, also of no flight
        (``iii flight-data pull --px4-log``: ``{"kind": "latest"}``,
        ``{"kind": "latest_flown"}``, ``{"kind": "id", "id": n}``,
        ``{"kind": "time", "time": "<ISO UTC>", "tolerance_seconds": s}``;
        the daemon checks them), or ``{"list": true}`` to only list PX4's logs
        (``iii flight-data px4-logs``). The daemon answers at once (``{"ok":
        true, "result": {"request": ...}}``) and refuses unless the aircraft
        is disarmed and landed and, for a download, III's arming authority can
        hold it on the ground; ``/cli/flight-data/status`` (``px4_log.request``)
        follows the request.
        """

        body = body if isinstance(body, dict) else {}
        flights = body.get("flights")
        if flights is not None and not (isinstance(flights, list) and all(isinstance(f, str) and valid_flight_id(f) for f in flights)):
            raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail="flights must be a list of flight ids")
        px4_logs = body.get("px4_logs")
        if px4_logs is not None and not (
            isinstance(px4_logs, list) and len(px4_logs) <= 16
            and all(isinstance(item, dict) and item.get("kind") in PX4_LOG_SELECTOR_KINDS for item in px4_logs)
        ):
            raise HTTPException(
                status_code=status.HTTP_400_BAD_REQUEST,
                detail="px4_logs must be a list of at most 16 selectors with kind latest, latest_flown, id or time",
            )
        list_logs = bool(body.get("list"))
        request_id = f"cli-{uuid.uuid4()}"
        requesters.note_command("remote-cli", request_id)
        reply = runtime_flight_data.request_px4_download(
            list(flights or []), all_flights=bool(body.get("all")), px4_logs=list(px4_logs or []) or None,
            list_logs=list_logs,
        )
        event_log.record_command_decision(
            command_id="flight_data.px4_list" if list_logs else "flight_data.px4_download",
            request_id=request_id,
            accepted=bool(reply.get("ok")),
            reason=None if reply.get("ok") else str(reply.get("error")),
            source=EventSource.RUNTIME,
            client_label="remote-cli",
            mutating=not list_logs,
        )
        return reply

    @app.post("/cli/flight-data/cut")
    def cli_flight_data_cut(body: dict = Body(default_factory=dict)) -> dict:
        """Cut the open flight (``iii flight-data cut [--note]``).

        Body: ``{"note": "battery swap"}`` (optional). The daemon closes the
        open flight cleanly (bag split and its metadata written, PX4's logs
        listed, journal and events copied) and opens the next; it answers once
        the closed flight is complete: ``{"ok": true, "result": {"closed",
        "opened"}}``. Refused while PX4 reports the aircraft armed or in the
        air, or a mission or custom operation is active.
        """

        body = body if isinstance(body, dict) else {}
        note = body.get("note")
        if note is not None and not isinstance(note, str):
            raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail="note must be text")
        request_id = f"cli-{uuid.uuid4()}"
        requesters.note_command("remote-cli", request_id)
        reply = runtime_flight_data.request_cut(note)
        event_log.record_command_decision(
            command_id=CommandId.FLIGHT_DATA_CUT.value,
            request_id=request_id,
            accepted=bool(reply.get("ok")),
            reason=None if reply.get("ok") else str(reply.get("error")),
            source=EventSource.RUNTIME,
            client_label="remote-cli",
            mutating=True,
        )
        if not reply.get("ok"):
            return {"ok": False, "code": reply.get("code"), "error": reply.get("error")}
        return {"ok": True, "result": {key: value for key, value in reply.items() if key != "ok"}}

    @app.get("/cli/px4/parameter-baseline")
    def cli_px4_parameter_baseline() -> dict:
        """Compare the flight controller's parameters with the profile's baseline."""

        return runtime_px4_baseline.state()

    @app.get("/cli/px4/parameters", response_model=Px4ParameterReading)
    def cli_px4_parameters(name: list[str] | None = Query(default=None)) -> dict:
        """Read the flight controller's parameters; nothing is written to it.

        ``?name=A&name=B`` reads those parameters (``missing`` lists the ones
        PX4 did not return); without a name, every parameter PX4 lists.
        ``iii px4 param-baseline --adopt`` takes the values into the baseline
        files of the ground computer's workspace. ``read`` is False, with
        ``detail``, when the PX4 link cannot be used.
        """

        if name:
            invalid = [item for item in name if not _PX4_PARAMETER_NAME.fullmatch(item)]
            if invalid:
                raise HTTPException(
                    status_code=status.HTTP_400_BAD_REQUEST,
                    detail=f"invalid PX4 parameter names: {', '.join(invalid[:5])}",
                )
        return runtime_px4_baseline.read(list(dict.fromkeys(name)) if name else None)

    @app.post("/cli/px4/parameter-baseline/apply")
    def cli_px4_parameter_baseline_apply() -> dict:
        """Write the baseline and reboot the flight controller, disarmed and landed only."""

        command_id = "px4.parameter_baseline.apply"
        request_id = f"cli-{uuid.uuid4()}"
        requesters.note_command("remote-cli", request_id)
        event_log.record_command_request(
            command_id=command_id,
            request_id=request_id,
            source=EventSource.RUNTIME,
            client_label="remote-cli",
            mutating=True,
        )
        # Unlike a runtime lifecycle mutation, this changes the flight
        # controller itself, so every profile needs live disarmed-and-landed
        # evidence.
        vehicle = vehicle_safety_state(runtime_px4_state.state())
        reason = RuntimeMutationGate(vehicle).rejection_reason(command_id)
        if reason is None:
            # The apply reboots the flight controller: never while the log
            # PX4 closed at the last cut still downloads.
            reason = runtime_flight_data.px4_log_blocking_reason()
        if reason is None:
            # Nor while the flight controller reboots already.
            reason = runtime_px4_reboot.active_reason()
        result: dict = {}
        if reason is None:
            try:
                # Required: PX4 parameters are never written unheld; the hold
                # ends at the apply's own bound (write, reboot, return).
                with runtime_arming_holds.holding(
                    PX4_PARAMETER_BASELINE,
                    "PX4 parameter baseline being written",
                    timeout_s=PX4_PARAMETER_BASELINE_HOLD_TIMEOUT_S,
                    required=True,
                ):
                    result = runtime_px4_baseline.apply()
            except ArmingHoldUnavailable as exc:
                reason = str(exc)
            except Exception as exc:
                reason = str(exc)
        event_log.record_command_decision(
            command_id=command_id,
            request_id=request_id,
            accepted=reason is None,
            reason=reason,
            source=EventSource.RUNTIME,
            client_label="remote-cli",
            mutating=True,
            details=result or None,
        )
        return {"accepted": reason is None, "message": reason, "result": result}

    @app.get("/cli/px4/reboot")
    def cli_px4_reboot_state() -> dict:
        """Whether the flight controller may reboot now (``iii px4 reboot``).

        ``{"allowed", "refusals": [{"code", "reason", "resolve",
        "overridable"}], "blocking", "iii_running", "px4_reboot"}``; nothing
        is sent to PX4.
        """

        return runtime_px4_reboot.state()

    @app.post("/cli/px4/reboot")
    def cli_px4_reboot(body: dict = Body(default_factory=dict)) -> dict:
        """Reboot the flight controller through the system daemon's PX4 link.

        Body: ``{"force": false}``. Refused unless the aircraft is provably
        disarmed and landed (``force`` overrides only a state that cannot be
        read), no mission, custom operation, PX4 log download, parameter
        baseline write or lifecycle command runs, and III's flight stack is
        stopped. Answers at once; ``/cli/px4/reboot/status`` follows it.
        """

        force = bool(body.get("force")) if isinstance(body, dict) else False
        request_id = f"cli-{uuid.uuid4()}"
        requesters.note_command("remote-cli", request_id)
        event_log.record_command_request(
            command_id=PX4_REBOOT_COMMAND_ID,
            request_id=request_id,
            source=EventSource.RUNTIME,
            client_label="remote-cli",
            mutating=True,
        )
        reply = runtime_px4_reboot.request(force=force)
        event_log.record_command_decision(
            command_id=PX4_REBOOT_COMMAND_ID,
            request_id=request_id,
            accepted=bool(reply.get("accepted")),
            reason=reply.get("message"),
            source=EventSource.RUNTIME,
            client_label="remote-cli",
            mutating=True,
            details={"force": force, "refusals": reply.get("refusals") or []},
        )
        return reply

    @app.get("/cli/px4/reboot/status")
    def cli_px4_reboot_status() -> dict:
        """The running or last flight controller reboot."""

        return {"px4_reboot": runtime_px4_reboot.status()}

    @app.post("/cli/commands", response_model=CommandResponse)
    def cli_command(
        request: CommandRequest,
    ) -> CommandResponse:
        # The gripper's operator override is the GUI's alone.
        refusal = override_refusal(request)
        if refusal is not None:
            event_log.record_command_decision(
                command_id=request.command_id,
                request_id=request.request_id,
                accepted=False,
                reason=refusal,
                source=EventSource.RUNTIME,
                client_label=request.client_label,
                mutating=True,
            )
            return CommandResponse(
                request_id=request.request_id,
                command_id=request.command_id,
                accepted=False,
                message=refusal,
                rejection=CommandRejection(
                    code=ErrorCode.FORBIDDEN,
                    message=refusal,
                    request_id=request.request_id,
                    command_id=request.command_id,
                ),
            )
        response, _result = dispatcher.start_action(request)
        return CommandResponse(
            request_id=response.request_id,
            command_id=response.command_id,
            accepted=response.accepted,
            message=response.message,
            rejection=response.rejection,
            result=response.result,
        )

    @app.get("/system/lifecycle")
    def system_lifecycle(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        """The daemon's running or latest lifecycle operation, step by step."""
        del session_metadata
        operation = runtime_lifecycle_progress.latest()
        return {"operation": operation.model_dump(mode="json") if operation is not None else None}

    @app.get("/cli/system/lifecycle")
    def cli_system_lifecycle(
        operation_id: str | None = None,
        since: int = 0,
        wait_sec: float = 0.0,
    ) -> dict:
        """The daemon's ``lifecycle_progress`` long poll (at most 25 s), for a remote CLI."""
        try:
            return runtime_lifecycle_progress.read(operation_id, since=since, wait_seconds=wait_sec)
        except Exception as exc:  # noqa: BLE001 - the daemon is down or restarting
            raise HTTPException(status_code=status.HTTP_503_SERVICE_UNAVAILABLE, detail=str(exc)) from exc

    @app.get("/events/recent", response_model=list[OperatorEvent])
    def recent_events(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> list[OperatorEvent]:
        del session_metadata
        return event_log.recent()

    @app.post("/runtime/daemon/start")
    def runtime_daemon_start(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        # One line with who asked (docs/flight-data.md "Requests").
        event_log.record_command_decision(
            command_id="runtime.daemon.start",
            request_id=f"daemon-start-{uuid.uuid4()}",
            accepted=True,
            reason=None,
            source=EventSource.RUNTIME,
            client_label=session_metadata.client_label,
            mutating=True,
        )
        return runtime_system.start_daemon().as_dict()

    @app.post("/runtime/daemon/restart")
    def runtime_daemon_restart(
        force: bool = False,
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        """Restart the system daemon (III goes down with it, then auto-boots).

        Refused in flight like ``iii system daemon restart`` (arming audit
        D1): the daemon's ``lifecycle_check`` decides; ``force`` overrides
        only a vehicle state PX4 has not reported (409 with the refusal).
        """
        request_id = f"daemon-restart-{uuid.uuid4()}"
        client_label = session_metadata.client_label
        del session_metadata
        requesters.note_command(client_label, request_id)
        # Announced: the daemon logs and records who asked before systemd stops it.
        refusal = daemon_stop_refusal(runtime_system.daemon_client, "daemon_restart", force=force,
                                      operation_id=request_id)
        event_log.record_command_decision(
            command_id="runtime.daemon.restart",
            request_id=request_id,
            accepted=refusal is None,
            reason=None if refusal is None else str(refusal.get("message")),
            source=EventSource.RUNTIME,
            client_label=client_label,
            mutating=True,
        )
        if refusal is not None:
            raise HTTPException(status_code=status.HTTP_409_CONFLICT, detail=refusal)
        return runtime_system.restart_daemon().as_dict()

    @app.get("/runtime/daemon/nodes")
    def runtime_daemon_nodes(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return {"managed_nodes": runtime_system.list_nodes()}

    @app.get("/runtime/daemon/services")
    def runtime_daemon_services(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return {"services": runtime_system.list_services()}

    @app.get("/runtime/daemon/log-dir/{entity_id}")
    def runtime_daemon_log_dir(
        entity_id: str,
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return {"entity_id": entity_id, "log_dir": entity_log_dir(entity_id)}

    def log_sources_payload() -> dict:
        session = runtime_log_sources.session()
        return {
            "sources": [source.as_dict() for source in runtime_log_sources.list_sources()],
            # The III session whose logs these are (None: fixed sources).
            "session": session.as_dict() if session is not None else None,
        }

    @app.get("/logs/sources")
    def logs_sources(
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return log_sources_payload()

    @app.get("/logs/{source_id}/tail")
    def logs_tail(
        source_id: str,
        lines: int = 200,
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        return {
            "source_id": source_id,
            "lines": tail_log_source(source_id, lines=lines),
        }

    @app.get("/logs/{source_id}/download")
    def logs_download(
        source_id: str,
        session_metadata: SessionMetadata = Depends(require_browser_session),
    ) -> dict:
        del session_metadata
        try:
            content = runtime_log_sources.download(source_id)
        except KeyError:
            rows = tail_log_source(source_id, lines=10_000)
            content = "\n".join(
                f"[{row['source_id']}] {row['line']}" for row in rows
            )
        return {"source_id": source_id, "content": content}

    @app.get("/cli/overviews")
    def cli_overviews() -> dict:
        """The stored powerline and pylon overviews as the onboard providers
        report them (``iii overview status``): validity, capture records,
        the PX4 origin they are projected into, and why they are unusable."""

        state = runtime_perception_status.powerline_state()
        return {
            "powerline": {
                "valid": state.stored_overview_valid,
                "stored_but_not_placeable": state.stored_overview_gnss_only,
                "source": state.stored_overview_source,
                "profile": state.stored_overview_profile,
                "capture": (
                    state.stored_overview_capture.model_dump(mode="json")
                    if state.stored_overview_capture
                    else None
                ),
                "world_origin": state.stored_overview_world_origin.model_dump(mode="json"),
                "degraded_reason": state.stored_overview_degraded_reason,
            },
            "pylons": state.pylon_overview.model_dump(mode="json"),
            "capture_max_age_s": state.overview_capture_max_age_s,
            "mission_overview_rejections": runtime_perception_status.mission_overview_rejections(),
        }

    @app.get("/cli/logs/sources")
    def cli_logs_sources() -> dict:
        return log_sources_payload()

    @app.get("/cli/logs/{source_id}/tail")
    def cli_logs_tail(
        source_id: str,
        lines: int = 200,
    ) -> dict:
        return {
            "source_id": source_id,
            "lines": tail_log_source(source_id, lines=lines),
        }

    @app.websocket("/logs/follow/{source_id}")
    async def logs_follow(
        websocket: WebSocket, source_id: str, token: str | None = None
    ):
        del token
        await websocket.accept()
        try:
            async for row in runtime_log_sources.follow(source_id, initial_lines=200):
                await websocket.send_json(row)
        except KeyError:
            await websocket.close(code=status.WS_1008_POLICY_VIOLATION)
        except WebSocketDisconnect:  # silent: the client went away
            return

    @app.websocket("/ws")
    async def websocket(websocket: WebSocket):
        # Snapshot hydration includes ROS service calls and filesystem-backed
        # recording discovery. Keep those blocking operations off the API loop
        # so browser heartbeats remain serviceable during initial connection.
        await asyncio.to_thread(hydrate_state_snapshot)
        connected = await runtime_state_bus.connect(websocket)
        if not connected:
            return
        try:
            while True:
                await websocket.receive_text()
        except WebSocketDisconnect:
            runtime_state_bus.disconnect(websocket)
            return

    return app


def classify_operational_safety(
    *,
    vehicle,
    transition_state,
    failed_mode,
    active_mode,
    perception_state,
    payload_state,
    mission_state,
    recent_context,
    perception_expected: bool = True,
) -> OperationalSafetyState:
    """Classify the highest-priority inspection fault from one state snapshot.

    ``perception_expected`` is False for a profile without perception, whose
    missions never have perception state to lose.
    """
    if vehicle.failsafe is True:
        return OperationalSafetyState(
            status="failsafe",
            summary="PX4 failsafe active",
            operator_action="Use RC or QGroundControl to assess and recover; do not restart inspection until the cause is cleared.",
            stop_required=True,
            source="PX4 VehicleStatus",
            recent_context=recent_context,
        )
    if transition_state.owner == "degraded_conflict":
        return OperationalSafetyState(
            status="transition_timeout",
            summary=transition_state.degraded_reason or "Control transition timed out",
            operator_action="Confirm PX4 Hold/Position and verify no autonomous setpoint owner remains.",
            stop_required=True,
            source="runtime control tracker",
            recent_context=recent_context,
        )
    transition_latest = getattr(transition_state, "latest", {})
    hold_interruption = transition_latest.get("mission_hold_termination") or {}
    intentionally_terminated_by_hold = (
        hold_interruption.get("completed") is True
        and "mission" in hold_interruption.get("interrupted_owners", [])
        and hold_interruption.get("command_id") == CommandId.PX4_HOLD.value
    )
    if failed_mode is not None and not intentionally_terminated_by_hold:
        return OperationalSafetyState(
            status="mission_error",
            summary=f"{failed_mode.display_name} behavior tree failed",
            operator_action="Take manual control with RC/QGroundControl, inspect logs and recording, then issue a fresh Start Inspection only after recovery.",
            stop_required=True,
            source="mission executor",
            recent_context=recent_context,
        )
    if (
        perception_expected
        and active_mode is not None
        and perception_state.source_availability == "unavailable"
    ):
        return OperationalSafetyState(
            status="perception_loss",
            summary="Perception state unavailable during mission",
            operator_action="Use Hold or manual takeover and restore perception before a fresh mission start.",
            stop_required=True,
            source="perception graph",
            recent_context=recent_context,
        )
    if (
        active_mode is not None
        and active_mode.mode_key == "cable_charging"
        and payload_state.source_availability == "unavailable"
    ):
        return OperationalSafetyState(
            status="charging_failure",
            summary="Charging payload status unavailable",
            operator_action="Do not command leave until latch and aircraft state are understood; recover with RC/QGroundControl if required.",
            stop_required=True,
            source="charger/gripper topics",
            recent_context=recent_context,
        )
    mission_owns_control = (
        transition_state.owner == "mission"
        or getattr(transition_state, "active_setpoint_owner", None)
        == "mission_executor"
    )
    if (
        not mission_owns_control
        and active_mode is None
        and mission_state.mission_state == "idle"
        and vehicle.in_air is True
        and any(mode.tree_finished for mode in mission_state.modes)
    ):
        return OperationalSafetyState(
            status="safe_recovery",
            summary="Mission ownership ended while aircraft remains airborne",
            operator_action="Maintain PX4 Hold and land or reposition with RC/QGroundControl.",
            stop_required=True,
            source="mission/PX4 reconciliation",
            recent_context=recent_context,
        )
    return OperationalSafetyState(recent_context=recent_context)

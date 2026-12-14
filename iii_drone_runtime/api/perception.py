"""Perception and powerline-overview runtime handlers."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Callable, Protocol

from iii_drone_contracts import (
    ActionStartResponse,
    CommandId,
    CommandRejection,
    CommandRequest,
    ErrorCode,
    EventSource,
    HandlerPermission,
    OverviewCapture,
    OverviewOrigin,
    PerceptionDomainState,
    PylonEndpoint,
    PylonOverviewStatus,
    Point3,
    PowerlineGeometry,
    PowerlineLineGeometry,
    ProjectionPlane,
    PowerlineDomainState,
)
from iii_drone_contracts.envelopes import Freshness, SourceAvailability

from .dispatch import DispatchRegistry
from .events import RuntimeEventLog
from ..ros_sampling import create_batched_subscription, create_periodic, create_sampled_subscription
from ..ros_services import (
    ONBOARD_SERVICE_RESPONSE_TIMEOUT_SECONDS,
    create_reentrant_client,
    wait_for_service_response,
)


PL_MAPPER_COMMAND_SERVICE = "/perception/pl_mapper/pl_mapper_command"
UPDATE_POWERLINE_OVERVIEW_SERVICE = "/mission/powerline_overview_provider/update_powerline_overview"
GET_POWERLINE_OVERVIEW_SERVICE = "/mission/powerline_overview_provider/get_powerline_overview"
CLEAR_POWERLINE_OVERVIEW_SERVICE = "/mission/powerline_overview_provider/clear_powerline_overview"
CAPTURE_CURRENT_PYLON_SERVICE = "/mission/pylon_overview_provider/capture_current_pylon"
CLEAR_PYLON_OVERVIEW_SERVICE = "/mission/pylon_overview_provider/clear_pylon_overview"


def _utc_now() -> datetime:
    return datetime.now(timezone.utc)


@dataclass(frozen=True)
class OperationalPermission:
    allowed: bool
    reasons: list[str]


class OperationalPermissionGate:
    def __init__(
        self,
        *,
        mission_state_provider: Callable[[], Any],
        operation_state_provider: Callable[[], Any],
        profile_restriction: str | None = None,
    ):
        self.mission_state_provider = mission_state_provider
        self.operation_state_provider = operation_state_provider
        # Set when the runtime profile has no powerline perception at all.
        self.profile_restriction = profile_restriction

    def mutating_permission(self, label: str) -> OperationalPermission:
        if self.profile_restriction:
            return OperationalPermission(allowed=False, reasons=[self.profile_restriction])
        reasons: list[str] = []
        mission = self.mission_state_provider()
        operation = self.operation_state_provider()
        if mission.latest.get("mission_active") is True or mission.mission_state == "active":
            reasons.append(f"{label} commands are disabled in Mission mode")
        if operation.latest.get("operation_active") is True or operation.active_operation_id:
            reasons.append(f"{label} commands are disabled while a custom operation action is active")
        return OperationalPermission(allowed=not reasons, reasons=reasons)


class PLMapperServiceAdapter(Protocol):
    def command(self, command: str, *, reset: bool = False) -> dict[str, Any]:
        ...


class PowerlineOverviewServiceAdapter(Protocol):
    def update(self, *, timeout_s: int, flight_id: str = "") -> dict[str, Any]:
        ...

    def clear(self) -> dict[str, Any]:
        ...


class PylonOverviewServiceAdapter(Protocol):
    def capture_current(self, *, pylon_id: int, replace_existing: bool, flight_id: str = "") -> dict[str, Any]:
        ...

    def clear(self) -> dict[str, Any]:
        ...


class UnavailablePLMapperServiceAdapter:
    def command(self, command: str, *, reset: bool = False) -> dict[str, Any]:
        del command, reset
        raise RuntimeError(f"PL mapper service unavailable: {PL_MAPPER_COMMAND_SERVICE}")


class RosPLMapperServiceAdapter:
    def __init__(self, *, node_provider: Callable[[], Any | None], service_name: str = PL_MAPPER_COMMAND_SERVICE):
        self.node_provider = node_provider
        self.service_name = service_name
        self._client = None

    def command(self, command: str, *, reset: bool = False) -> dict[str, Any]:
        from iii_drone_interfaces.msg import PLMapperCommand as PLMapperCommandMsg
        from iii_drone_interfaces.srv import PLMapperCommand
        node = self.node_provider()
        if node is None:
            raise RuntimeError("runtime ROS node is not available for PL mapper commands")
        if self._client is None:
            self._client = create_reentrant_client(node, PLMapperCommand, self.service_name)
        if not self._client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f"PL mapper service unavailable: {self.service_name}")
        request = PLMapperCommand.Request()
        request.pl_mapper_cmd.reset = bool(reset)
        request.pl_mapper_cmd.command = {
            "start": PLMapperCommandMsg.PL_MAPPER_CMD_START,
            "stop": PLMapperCommandMsg.PL_MAPPER_CMD_STOP,
            "pause": PLMapperCommandMsg.PL_MAPPER_CMD_PAUSE,
            "freeze": PLMapperCommandMsg.PL_MAPPER_CMD_FREEZE,
        }[command]
        response = wait_for_service_response(
            self._client,
            request,
            timeout_sec=ONBOARD_SERVICE_RESPONSE_TIMEOUT_SECONDS,
            label="PL mapper command response",
        )
        success = response.pl_mapper_ack == PLMapperCommand.Response.PL_MAPPER_ACK_SUCCESS
        return {
            "success": bool(success),
            "ack": int(response.pl_mapper_ack),
            "command": command,
            "reset": bool(reset),
            "service_name": self.service_name,
        }


class UnavailablePowerlineOverviewServiceAdapter:
    def update(self, *, timeout_s: int, flight_id: str = "") -> dict[str, Any]:
        del timeout_s, flight_id
        raise RuntimeError(f"powerline overview service unavailable: {UPDATE_POWERLINE_OVERVIEW_SERVICE}")

    def clear(self) -> dict[str, Any]:
        raise RuntimeError(f"powerline overview service unavailable: {CLEAR_POWERLINE_OVERVIEW_SERVICE}")


class RosPowerlineOverviewServiceAdapter:
    def __init__(self, *, node_provider: Callable[[], Any | None]):
        self.node_provider = node_provider
        self._clients: dict[str, Any] = {}

    def update(self, *, timeout_s: int, flight_id: str = "") -> dict[str, Any]:
        from iii_drone_interfaces.srv import GetPowerlineOverview, UpdatePowerlineOverview

        update = self._call(
            UpdatePowerlineOverview,
            UPDATE_POWERLINE_OVERVIEW_SERVICE,
            timeout_sec=max(ONBOARD_SERVICE_RESPONSE_TIMEOUT_SECONDS, timeout_s + 1.0),
            timeout_s=timeout_s,
            flight_id=flight_id or "",
        )
        if not update.success:
            # The provider's reason is what the operator acts on (for
            # example "RTK not fixed: ...; wait for ...").
            return {
                "success": False,
                "message": str(getattr(update, "message", "")) or "powerline overview provider rejected storage",
            }
        stored = self._call(GetPowerlineOverview, GET_POWERLINE_OVERVIEW_SERVICE, timeout_sec=ONBOARD_SERVICE_RESPONSE_TIMEOUT_SECONDS)
        return {
            "success": bool(stored.success),
            "message": str(getattr(stored, "message", "")) or str(getattr(update, "message", "")),
            "overview_in_frame": bool(stored.overview_in_frame),
            "overview_gnss_only": bool(stored.overview_gnss_only),
            "overview_source": str(stored.overview_source),
            "capture": _overview_capture(getattr(update, "capture", None)).model_dump(mode="json"),
            "world_origin": _overview_origin(getattr(stored, "world_origin", None)).model_dump(mode="json"),
            "stored_powerline": _ros_message_to_dict(stored.stored_powerline),
        }

    def clear(self) -> dict[str, Any]:
        from iii_drone_interfaces.srv import ClearPowerlineOverview

        response = self._call(
            ClearPowerlineOverview,
            CLEAR_POWERLINE_OVERVIEW_SERVICE,
            timeout_sec=ONBOARD_SERVICE_RESPONSE_TIMEOUT_SECONDS,
        )
        return {"success": bool(response.success), "message": str(response.message)}

    def _call(self, service_type: Any, service_name: str, *, timeout_sec: float, **fields: Any) -> Any:
        node = self.node_provider()
        if node is None:
            raise RuntimeError("runtime ROS node is unavailable")
        client = self._clients.get(service_name)
        if client is None:
            client = create_reentrant_client(node, service_type, service_name)
            self._clients[service_name] = client
        if not client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f"ROS service unavailable: {service_name}")
        request = service_type.Request()
        for name, value in fields.items():
            setattr(request, name, value)
        return wait_for_service_response(
            client,
            request,
            timeout_sec=timeout_sec,
            label=service_name,
        )


class UnavailablePylonOverviewServiceAdapter:
    def capture_current(self, *, pylon_id: int, replace_existing: bool, flight_id: str = "") -> dict[str, Any]:
        del pylon_id, replace_existing, flight_id
        raise RuntimeError(f"pylon capture service unavailable: {CAPTURE_CURRENT_PYLON_SERVICE}")

    def clear(self) -> dict[str, Any]:
        raise RuntimeError(f"pylon clear service unavailable: {CLEAR_PYLON_OVERVIEW_SERVICE}")


class RosPylonOverviewServiceAdapter(RosPowerlineOverviewServiceAdapter):
    def capture_current(self, *, pylon_id: int, replace_existing: bool, flight_id: str = "") -> dict[str, Any]:
        from iii_drone_interfaces.srv import CaptureCurrentPylon

        response = self._call(
            CaptureCurrentPylon,
            CAPTURE_CURRENT_PYLON_SERVICE,
            timeout_sec=ONBOARD_SERVICE_RESPONSE_TIMEOUT_SECONDS,
            id=pylon_id,
            replace_existing=replace_existing,
            flight_id=flight_id or "",
        )
        return {
            "success": bool(response.success),
            "message": str(response.message),
            "captured_at": _ros_stamp_to_iso(response.captured_at),
            "captured_pylon": _ros_message_to_dict(response.captured_pylon),
            "gnss_reference_valid": bool(response.gnss_reference_valid),
            "persistence_source": str(response.persistence_source),
            "capture": _overview_capture(getattr(response, "capture", None)).model_dump(mode="json"),
            "stored_pylon_overview": _ros_message_to_dict(response.stored_pylon_overview),
        }

    def clear(self) -> dict[str, Any]:
        from iii_drone_interfaces.srv import ClearPylonOverview

        response = self._call(ClearPylonOverview, CLEAR_PYLON_OVERVIEW_SERVICE, timeout_sec=ONBOARD_SERVICE_RESPONSE_TIMEOUT_SECONDS)
        return {
            "success": bool(response.success),
            "message": str(response.message),
            "stored_pylon_overview": _ros_message_to_dict(response.stored_pylon_overview),
        }


class PerceptionStatusCache:
    def __init__(self, *, overview_stale_after_seconds: float = 3.0, minimum_capture_line_count: int = 4):
        self.overview_stale_after = overview_stale_after_seconds
        self.minimum_capture_line_count = minimum_capture_line_count
        self._pl_mapper_state: str | None = None
        self._pl_direction_status: str | None = None
        self._hough_status: str | None = None
        self._stored_overview_status: str | None = None
        self._stored_pylon_status: str | None = None
        self._pylon_overview = PylonOverviewStatus()
        self._pylon_typed_received = False
        self._live_geometry = PowerlineGeometry()
        self._stored_geometry = PowerlineGeometry()
        self._stored_overview_source = "none"
        self._stored_overview_valid = False
        self._stored_overview_gnss_only = False
        self._stored_overview_profile = ""
        self._stored_overview_world_origin = OverviewOrigin()
        self._stored_overview_capture: OverviewCapture | None = None
        self._stored_overview_degraded_reason: str | None = None
        self._stored_powerline_typed_received = False
        self._live_powerline_line_count: int | None = None
        # Each newest live line's frame (SingleLine.header.frame_id; the PL
        # mapper publishes in the drone frame), for the capture refusal.
        self._live_line_frames: list[str] = []
        self._last_perception_update_at: datetime | None = None
        self._last_powerline_update_at: datetime | None = None
        self._last_stored_overview_update_at: datetime | None = None
        self._last_pylon_update_at: datetime | None = None
        self._last_live_powerline_sample_at: datetime | None = None
        # The PL mapper's estimate of the newest live lines (Powerline.estimate).
        self._live_powerline_estimate: str = "unspecified"
        self._last_live_measurement_at: datetime | None = None
        self._live_powerline_publisher_available = False

    def subscribe(self, node: Any) -> list[Any]:
        try:
            from iii_drone_interfaces.msg import (
                Powerline,
                PowerlineOverviewStatus,
                PylonOverviewStatus as PylonOverviewStatusMsg,
                StringStamped,
            )
        except Exception:  # silent: not installed in this environment; the fallback stands in
            return []
        subscriptions = [
            create_batched_subscription(node, StringStamped, "/perception/pl_mapper/state", self.handle_pl_mapper_state, 10),
            create_batched_subscription(node, StringStamped, "/perception/pl_dir_computer/status", self.handle_pl_direction_status, 10),
            create_batched_subscription(node, StringStamped, "/perception/hough_transformer/status", self.handle_hough_status, 10),
            create_batched_subscription(node, StringStamped, "/mission/powerline_overview_provider/stored_powerline_status", self.handle_stored_overview_status, 10),
            create_batched_subscription(node, StringStamped, "/mission/pylon_overview_provider/stored_pylon_status", self.handle_stored_pylon_status, 10),
            create_batched_subscription(node, PylonOverviewStatusMsg, "/mission/pylon_overview_provider/overview_status", self.handle_pylon_overview_status, 10),
            # 40 Hz during missions; the cache only needs the newest estimate.
            create_sampled_subscription(node, Powerline, "/perception/pl_mapper/powerline", self.handle_live_powerline, 10),
            create_batched_subscription(node, PowerlineOverviewStatus, "/mission/powerline_overview_provider/overview_status", self.handle_powerline_overview_status, 10),
        ]
        if hasattr(node, "create_timer"):
            subscriptions.append(create_periodic(node, 1.0, lambda: self.refresh_graph_state(node)))
        self.refresh_graph_state(node)
        return subscriptions

    def handle_pl_mapper_state(self, message: Any) -> None:
        self._pl_mapper_state = str(getattr(message, "data"))
        self._last_perception_update_at = _utc_now()

    def handle_pl_direction_status(self, message: Any) -> None:
        self._pl_direction_status = str(getattr(message, "data"))
        self._last_perception_update_at = _utc_now()

    def handle_hough_status(self, message: Any) -> None:
        self._hough_status = str(getattr(message, "data"))
        self._last_perception_update_at = _utc_now()

    def handle_stored_overview_status(self, message: Any) -> None:
        self._stored_overview_status = str(getattr(message, "data"))
        self._last_stored_overview_update_at = _utc_now()
        self._last_powerline_update_at = self._last_stored_overview_update_at

    def handle_stored_pylon_status(self, message: Any) -> None:
        self._stored_pylon_status = str(getattr(message, "data"))
        self._last_pylon_update_at = _utc_now()

    def handle_pylon_overview_status(self, message: Any) -> None:
        received_at = _utc_now()
        overview = getattr(message, "overview", None)
        self._pylon_overview = PylonOverviewStatus(
            valid=bool(getattr(message, "valid", False)),
            pylon_count=int(getattr(message, "pylon_count", 0)),
            pylon_ids=[int(value) for value in getattr(message, "pylon_ids", [])],
            frame_id=str(getattr(overview, "frame_id", "")),
            pylons=[
                PylonEndpoint(id=int(pylon.id), x=float(pylon.x), y=float(pylon.y))
                for pylon in getattr(overview, "pylons", [])
            ],
            overview_in_frame=bool(getattr(message, "overview_in_frame", False)),
            overview_gnss_only=bool(getattr(message, "overview_gnss_only", False)),
            overview_source=str(getattr(message, "overview_source", "none")),
            persistence_file_present=bool(getattr(message, "persistence_file_present", False)),
            source_timestamp=_ros_stamp_to_datetime(getattr(message, "stamp", None)),
            freshness=Freshness.FRESH,
            degraded_reason=str(getattr(message, "degraded_reason", "")) or None,
            profile=str(getattr(message, "profile", "")),
            world_origin=_overview_origin(getattr(overview, "world_origin", None)),
            captures=[_overview_capture(capture) for capture in getattr(message, "captures", [])],
        )
        self._pylon_typed_received = True
        self._last_pylon_update_at = received_at

    def mission_overview_rejections(self, *, now: datetime | None = None) -> list[str]:
        current = now or _utc_now()
        reasons: list[str] = []
        if self._last_stored_overview_update_at is None:
            reasons.append("stored powerline overview status has not been received")
        elif (current - self._last_stored_overview_update_at).total_seconds() > self.overview_stale_after:
            reasons.append("stored powerline overview status is stale")
        elif self._stored_powerline_typed_received and not self._stored_overview_valid:
            if self._stored_overview_degraded_reason:
                reasons.append(self._stored_overview_degraded_reason)
            else:
                reasons.append(
                    "stored powerline GNSS data is unavailable in the active world frame"
                    if self._stored_overview_gnss_only
                    else "no valid powerline overview is stored"
                )
        elif not self._stored_powerline_typed_received and not (self._stored_overview_status or "").lower().startswith("powerline stored"):
            reasons.append(self._stored_overview_status or "no valid powerline overview is stored")

        if self._last_pylon_update_at is None:
            reasons.append("stored pylon overview status has not been received")
        elif (current - self._last_pylon_update_at).total_seconds() > self.overview_stale_after:
            reasons.append("stored pylon overview status is stale")
        elif self._pylon_typed_received and not self._pylon_overview.valid:
            reasons.append(self._pylon_overview.degraded_reason or "no valid two-pylon overview is stored")
        elif not self._pylon_typed_received and not (self._stored_pylon_status or "").lower().startswith("pylon overview stored"):
            reasons.append(self._stored_pylon_status or "no valid two-pylon overview is stored")
        return reasons

    def handle_live_powerline(self, message: Any) -> None:
        now = _utc_now()
        self._live_powerline_estimate = powerline_estimate_label(message)
        self._last_live_measurement_at = _ros_stamp_to_datetime(getattr(message, "last_measurement_stamp", None))
        lines = list(getattr(message, "lines", []))
        self._live_powerline_line_count = len(lines)
        self._live_line_frames = [
            str(getattr(getattr(line, "header", None), "frame_id", "") or "") for line in lines
        ]
        self._last_live_powerline_sample_at = now
        self._last_powerline_update_at = now
        self._live_powerline_publisher_available = True
        self._live_geometry = _powerline_geometry(message)

    def handle_powerline_overview_status(self, message: Any) -> None:
        self._stored_powerline_typed_received = True
        self._stored_overview_valid = bool(getattr(message, "valid", False))
        self._stored_overview_gnss_only = bool(getattr(message, "overview_gnss_only", False))
        self._stored_overview_source = str(getattr(message, "overview_source", "none"))
        self._stored_geometry = _powerline_geometry(getattr(message, "overview", None))
        self._stored_overview_profile = str(getattr(message, "profile", ""))
        self._stored_overview_world_origin = _overview_origin(getattr(message, "world_origin", None))
        capture = _overview_capture(getattr(message, "capture", None))
        self._stored_overview_capture = capture if capture.captured_at is not None else None
        self._stored_overview_degraded_reason = str(getattr(message, "degraded_reason", "")) or None
        self._last_stored_overview_update_at = _utc_now()
        self._last_powerline_update_at = self._last_stored_overview_update_at

    def refresh_graph_state(self, node: Any) -> None:
        count_publishers = getattr(node, "count_publishers", None)
        if count_publishers is None:
            return
        try:
            self._live_powerline_publisher_available = count_publishers("/perception/pl_mapper/powerline") > 0
        except Exception:  # silent: a status read never fails; the fallback stands in
            return
        if self._live_powerline_publisher_available and self._live_powerline_line_count is not None:
            self._last_powerline_update_at = _utc_now()

    def powerline_capture_rejections(self, *, now: datetime | None = None) -> list[str]:
        current = now or _utc_now()
        reasons: list[str] = []
        if not self._live_powerline_publisher_available:
            reasons.append("live powerline publisher is unavailable")
        if self._last_live_powerline_sample_at is None:
            reasons.append("no live powerline sample has been received")
        elif (current - self._last_live_powerline_sample_at).total_seconds() > self.overview_stale_after:
            reasons.append("live powerline sample is stale")
        if (self._live_powerline_line_count or 0) < self.minimum_capture_line_count:
            # Which lines the mapper had (W7 5.7d, N90: "at least 4 ... are
            # required" alone did not say whether the mapper saw too little or
            # the aircraft was not where the conductors are in view).
            reasons.append(
                f"at least {self.minimum_capture_line_count} live powerline lines are required; "
                f"{self.live_lines_summary()}"
            )
        if self._live_powerline_estimate in HELD_POWERLINE_ESTIMATES:
            reasons.append(f"live powerline lines are {self._live_powerline_estimate}, not measured")
        mapper_state = (self._pl_mapper_state or "").strip().lower()
        if not any(label in mapper_state for label in ("running", "active", "started")):
            reasons.append("PL mapper is not actively producing an overview")
        if self._last_perception_update_at is None:
            reasons.append("perception health state is unavailable")
        elif (current - self._last_perception_update_at).total_seconds() > self.overview_stale_after:
            reasons.append("perception health state is stale")
        return reasons

    def live_lines_summary(self, *, limit: int = 8) -> str:
        """The PL mapper's newest live lines as a refusal names them.

        Count, estimate and each line's id and position in its own frame (the
        PL mapper's lines are in the drone frame: x forward, z up from the
        aircraft), plus whether the radar has it in view, e.g. "the PL mapper
        has 1 live line (measured): id 1 at [-5.71, -1.50, 6.32] m (drone
        frame, in view)".
        """
        count = self._live_powerline_line_count
        if count is None:
            return "the PL mapper has published no live lines"
        estimate = self._live_powerline_estimate
        if count == 0:
            return f"the PL mapper has no live lines ({estimate})"
        described = []
        for index, line in enumerate(self._live_geometry.lines[:limit]):
            frame = self._live_line_frames[index] if index < len(self._live_line_frames) else ""
            position = line.position
            described.append(
                f"id {line.id} at [{position.x:.2f}, {position.y:.2f}, {position.z:.2f}] m "
                f"({(frame or 'unknown') + ' frame'}, {'in view' if line.in_field_of_view else 'out of view'})"
            )
        more = f"; {count - len(described)} more" if count > len(described) else ""
        noun = "line" if count == 1 else "lines"
        return f"the PL mapper has {count} live {noun} ({estimate}): " + "; ".join(described) + more

    def perception_state(self, *, permission: OperationalPermission | None = None) -> PerceptionDomainState:
        latest = {
            "pl_mapper_state": self._pl_mapper_state or "Unknown",
            "pl_direction_status": self._pl_direction_status or "Unknown",
            "hough_status": self._hough_status or "Unknown",
            "permissions": _permission_payload(permission),
        }
        return PerceptionDomainState(
            source_label="perception_status",
            source_timestamp=self._last_perception_update_at,
            freshness=Freshness.FRESH if self._last_perception_update_at else Freshness.UNKNOWN,
            source_availability=SourceAvailability.AVAILABLE if self._last_perception_update_at else SourceAvailability.UNAVAILABLE,
            degraded_reason=None if self._last_perception_update_at else "perception status topics have not been received",
            latest=latest,
            pl_mapper_state=latest["pl_mapper_state"],
            pl_direction_status=latest["pl_direction_status"],
            hough_status=latest["hough_status"],
        )

    def powerline_state(self, *, permission: OperationalPermission | None = None) -> PowerlineDomainState:
        now = _utc_now()
        if self._live_powerline_publisher_available and self._live_powerline_line_count is not None:
            self._last_powerline_update_at = now
        pylon_overview = self._pylon_overview
        if self._last_pylon_update_at is None:
            pylon_overview = pylon_overview.model_copy(
                update={
                    "freshness": Freshness.UNKNOWN,
                    "degraded_reason": pylon_overview.degraded_reason
                    or "stored pylon overview status has not been received",
                }
            )
        elif (now - self._last_pylon_update_at).total_seconds() > self.overview_stale_after:
            pylon_overview = pylon_overview.model_copy(
                update={
                    "freshness": Freshness.STALE,
                    "degraded_reason": "stored pylon overview status is stale",
                }
            )
        live_status = "available" if self._live_powerline_line_count else ("running" if self._live_powerline_publisher_available else "unknown")
        if self._live_powerline_line_count and self._live_powerline_estimate in HELD_POWERLINE_ESTIMATES:
            # Lines the mapper holds (paused, frozen) are not a current detection.
            live_status = f"held ({self._live_powerline_estimate})"
        latest = {
            "stored_overview_status": self._stored_overview_status or "Unknown",
            "stored_pylon_status": self._stored_pylon_status or "Unknown",
            "pylon_overview": pylon_overview.model_dump(mode="json"),
            "mission_overview_rejections": self.mission_overview_rejections(),
            "live_powerline_line_count": self._live_powerline_line_count,
            "live_perception_status": live_status,
            "live_powerline_estimate": self._live_powerline_estimate,
            "last_live_measurement_at": self._last_live_measurement_at.isoformat()
            if self._last_live_measurement_at
            else None,
            "live_powerline_publisher_available": self._live_powerline_publisher_available,
            "last_live_powerline_sample_at": self._last_live_powerline_sample_at.isoformat()
            if self._last_live_powerline_sample_at
            else None,
            "capture_ready": not self.powerline_capture_rejections(),
            "capture_rejections": self.powerline_capture_rejections(),
            "permissions": _permission_payload(permission),
        }
        return PowerlineDomainState(
            source_label="powerline_status",
            source_timestamp=self._last_powerline_update_at,
            freshness=Freshness.FRESH if self._last_powerline_update_at else Freshness.UNKNOWN,
            source_availability=SourceAvailability.AVAILABLE if self._last_powerline_update_at else SourceAvailability.UNAVAILABLE,
            degraded_reason=None if self._last_powerline_update_at else "powerline status topics have not been received",
            latest=latest,
            stored_overview_status=latest["stored_overview_status"],
            live_perception_status=live_status,
            pylon_overview=pylon_overview,
            live_geometry=self._live_geometry,
            stored_geometry=self._stored_geometry,
            stored_overview_source=self._stored_overview_source,
            stored_overview_valid=self._stored_overview_valid,
            stored_overview_gnss_only=self._stored_overview_gnss_only,
            stored_overview_profile=self._stored_overview_profile,
            stored_overview_world_origin=self._stored_overview_world_origin,
            stored_overview_capture=self._stored_overview_capture,
            stored_overview_degraded_reason=self._stored_overview_degraded_reason,
        )


def _permission_payload(permission: OperationalPermission | None) -> dict[str, Any]:
    return {
        "mutating_commands_allowed": permission.allowed if permission else None,
        "mutation_rejections": permission.reasons if permission else [],
    }


PL_MAPPER_COMMANDS = {
    CommandId.PERCEPTION_PL_MAPPER_START.value: "start",
    CommandId.PERCEPTION_PL_MAPPER_STOP.value: "stop",
    CommandId.PERCEPTION_PL_MAPPER_FREEZE.value: "freeze",
    CommandId.PERCEPTION_PL_MAPPER_PAUSE.value: "pause",
}


class PerceptionCommandHandlers:
    def __init__(
        self,
        *,
        status_cache: PerceptionStatusCache,
        permission_gate: OperationalPermissionGate,
        pl_mapper_service: PLMapperServiceAdapter,
        overview_service: PowerlineOverviewServiceAdapter,
        pylon_service: PylonOverviewServiceAdapter,
        event_log: RuntimeEventLog,
        flight_id_provider: Callable[[], str | None] | None = None,
        vehicle_position_provider: Callable[[], str] | None = None,
    ):
        self.status_cache = status_cache
        self.permission_gate = permission_gate
        self.pl_mapper_service = pl_mapper_service
        self.overview_service = overview_service
        self.pylon_service = pylon_service
        self.event_log = event_log
        # The system daemon's open flight, recorded with each capture.
        self.flight_id_provider = flight_id_provider
        # Where the aircraft is, for a refused powerline overview store: the
        # refusal (journal, GUI) says where it was and which lines it saw.
        self.vehicle_position_provider = vehicle_position_provider

    def register(self, registry: DispatchRegistry) -> None:
        for command_id in PL_MAPPER_COMMANDS:
            registry.register_action(
                command_id,
                self.handle,
                permission=HandlerPermission.MUTATING,
                transport="ros_service",
                summary=f"PL mapper {PL_MAPPER_COMMANDS[command_id]}",
            )
        registry.register_action(
            CommandId.POWERLINE_OVERVIEW_UPDATE.value,
            self.handle,
            permission=HandlerPermission.MUTATING,
            transport="ros_service",
            summary="Update stored powerline overview",
        )
        for command_id, summary in (
            (CommandId.POWERLINE_OVERVIEW_CLEAR.value, "Clear stored powerline overview"),
            (CommandId.PYLON_CAPTURE_CURRENT.value, "Capture current aircraft position as pylon endpoint"),
            (CommandId.PYLON_OVERVIEW_CLEAR.value, "Clear stored pylon overview"),
        ):
            registry.register_action(
                command_id,
                self.handle,
                permission=HandlerPermission.MUTATING,
                transport="ros_service",
                summary=summary,
            )

    def handle(self, request: CommandRequest) -> ActionStartResponse:
        permission = self.permission_gate.mutating_permission("perception")
        if not permission.allowed:
            return self._reject(request, "; ".join(permission.reasons), ErrorCode.FORBIDDEN)
        try:
            if request.command_id == CommandId.POWERLINE_OVERVIEW_UPDATE.value:
                readiness_rejections = self.status_cache.powerline_capture_rejections()
                if readiness_rejections:
                    return self._reject(
                        request,
                        "; ".join([*readiness_rejections, self._vehicle_position()]),
                        ErrorCode.DEGRADED_STATE,
                    )
            if request.command_id in PL_MAPPER_COMMANDS:
                result = self.pl_mapper_service.command(
                    PL_MAPPER_COMMANDS[request.command_id],
                    reset=bool(request.parameters.get("reset", False)),
                )
            elif request.command_id == CommandId.POWERLINE_OVERVIEW_UPDATE.value:
                # Storing the overview only stores it: the PL mapper keeps its
                # state (user decision 2026-12-11). Before, the Runtime froze
                # the mapper here (2026-12-08: the frozen lines followed the
                # aircraft for 23 minutes) and then stopped it.
                result = self.overview_service.update(
                    timeout_s=int(request.parameters.get("timeout_s", 5)),
                    flight_id=self._flight_id(),
                )
            elif request.command_id == CommandId.PYLON_CAPTURE_CURRENT.value:
                result = self.pylon_service.capture_current(
                    pylon_id=int(request.parameters.get("pylon_id", 0)),
                    replace_existing=bool(request.parameters.get("replace_existing", False)),
                    flight_id=self._flight_id(),
                )
            elif request.command_id == CommandId.PYLON_OVERVIEW_CLEAR.value:
                result = self.pylon_service.clear()
            elif request.command_id == CommandId.POWERLINE_OVERVIEW_CLEAR.value:
                result = self.overview_service.clear()
            else:
                return self._reject(request, "unsupported perception command", ErrorCode.HANDLER_UNAVAILABLE)
        except Exception as exc:
            return self._reject(request, str(exc), ErrorCode.HANDLER_UNAVAILABLE)
        if not result.get("success", False):
            reason = str(result.get("message") or "perception provider rejected the command")
            if request.command_id == CommandId.POWERLINE_OVERVIEW_UPDATE.value:
                reason = f"{reason}; {self.status_cache.live_lines_summary()}; {self._vehicle_position()}"
            response = self._reject(request, reason, ErrorCode.DEGRADED_STATE)
            return response.model_copy(
                update={
                    "result": {
                        "result": result,
                        "perception": self.status_cache.perception_state(permission=permission).model_dump(mode="json"),
                        "powerline": self.status_cache.powerline_state(permission=permission).model_dump(mode="json"),
                    }
                }
            )
        return ActionStartResponse(
            request_id=request.request_id,
            command_id=request.command_id,
            accepted=True,
            started=False,
            result={
                "result": result,
                "perception": self.status_cache.perception_state(permission=permission).model_dump(mode="json"),
                "powerline": self.status_cache.powerline_state(permission=permission).model_dump(mode="json"),
            },
        )

    def _vehicle_position(self) -> str:
        if self.vehicle_position_provider is None:
            return "the vehicle position is not available to the Runtime API"
        try:
            return str(self.vehicle_position_provider())
        except Exception as exc:  # silent: a refusal is still sent; it names the failed read
            return f"the vehicle position could not be read ({type(exc).__name__}: {exc})"

    def _flight_id(self) -> str:
        if self.flight_id_provider is None:
            return ""
        try:
            return str(self.flight_id_provider() or "")
        except Exception:  # silent: a status read never fails; the fallback stands in
            return ""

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


def register_perception_command_handlers(
    registry: DispatchRegistry,
    *,
    status_cache: PerceptionStatusCache,
    permission_gate: OperationalPermissionGate,
    pl_mapper_service: PLMapperServiceAdapter,
    overview_service: PowerlineOverviewServiceAdapter,
    pylon_service: PylonOverviewServiceAdapter,
    event_log: RuntimeEventLog,
    flight_id_provider: Callable[[], str | None] | None = None,
    vehicle_position_provider: Callable[[], str] | None = None,
) -> PerceptionCommandHandlers:
    handlers = PerceptionCommandHandlers(
        status_cache=status_cache,
        permission_gate=permission_gate,
        pl_mapper_service=pl_mapper_service,
        overview_service=overview_service,
        pylon_service=pylon_service,
        event_log=event_log,
        flight_id_provider=flight_id_provider,
        vehicle_position_provider=vehicle_position_provider,
    )
    handlers.register(registry)
    return handlers


def _ros_stamp_to_datetime(stamp: Any) -> datetime | None:
    if stamp is None:
        return None
    seconds = int(getattr(stamp, "sec", 0))
    nanoseconds = int(getattr(stamp, "nanosec", 0))
    if seconds == 0 and nanoseconds == 0:
        return None
    return datetime.fromtimestamp(seconds + nanoseconds / 1_000_000_000, tz=timezone.utc)


def _ros_stamp_to_iso(stamp: Any) -> str | None:
    value = _ros_stamp_to_datetime(stamp)
    return value.isoformat() if value else None


def _ros_message_to_dict(message: Any) -> dict[str, Any]:
    try:
        from rosidl_runtime_py.convert import message_to_ordereddict

        return dict(message_to_ordereddict(message))
    except Exception:  # silent: not installed in this environment; the fallback stands in
        return {
            name: getattr(message, name)
            for name in getattr(message, "get_fields_and_field_types", lambda: {})()
        }


_FIX_TYPE_LABELS = {
    0: "no fix",
    1: "no fix",
    2: "2D fix",
    3: "3D fix",
    4: "DGPS",
    5: "RTK float",
    6: "RTK fixed",
    8: "extrapolated",
}


def _finite_or_none(value: Any) -> float | None:
    try:
        number = float(value)
    except (TypeError, ValueError):  # silent: not a valid value; the fallback stands in
        return None
    return number if number == number and abs(number) != float("inf") else None


def _overview_origin(message: Any) -> OverviewOrigin:
    if message is None or not bool(getattr(message, "valid", False)):
        return OverviewOrigin()
    return OverviewOrigin(
        valid=True,
        ref_timestamp_us=int(getattr(message, "ref_timestamp", 0)),
        ref_lat_deg=_finite_or_none(getattr(message, "ref_lat", None)),
        ref_lon_deg=_finite_or_none(getattr(message, "ref_lon", None)),
        ref_alt_m=_finite_or_none(getattr(message, "ref_alt", None)),
    )


def _overview_capture(message: Any) -> OverviewCapture:
    if message is None:
        return OverviewCapture()
    fix_type = int(getattr(message, "gnss_fix_type", 0))
    return OverviewCapture(
        format_version=int(getattr(message, "format_version", 0)),
        profile=str(getattr(message, "profile", "")),
        captured_at=_ros_stamp_to_datetime(getattr(message, "captured_at", None)),
        flight_id=str(getattr(message, "flight_id", "")),
        source=str(getattr(message, "source", "")),
        capture_origin=_overview_origin(getattr(message, "capture_origin", None)),
        gnss_fix_type=fix_type,
        gnss_fix=_FIX_TYPE_LABELS.get(fix_type, "unknown"),
        gnss_eph_m=_finite_or_none(getattr(message, "gnss_eph", None)),
        gnss_epv_m=_finite_or_none(getattr(message, "gnss_epv", None)),
        position_eph_m=_finite_or_none(getattr(message, "position_eph", None)),
        position_epv_m=_finite_or_none(getattr(message, "position_epv", None)),
        dead_reckoning=bool(getattr(message, "dead_reckoning", False)),
        item_count=int(getattr(message, "item_count", 0)),
    )


def _point3(value: Any) -> Point3:
    return Point3(
        x=float(getattr(value, "x", 0.0)),
        y=float(getattr(value, "y", 0.0)),
        z=float(getattr(value, "z", 0.0)),
    )


# Powerline.estimate (iii_drone_interfaces): what the PL mapper's lines are.
POWERLINE_ESTIMATE_LABELS = {0: "unspecified", 1: "measured", 2: "predicted", 3: "frozen", 4: "none"}
# Lines the mapper did not measure: no current detection.
HELD_POWERLINE_ESTIMATES = frozenset({"predicted", "frozen", "none"})


def powerline_estimate_label(message: Any) -> str:
    """The estimate of a Powerline message; "unspecified" for publishers and recordings without the field."""
    value = getattr(message, "estimate", 0)
    try:
        return POWERLINE_ESTIMATE_LABELS.get(int(value), f"unknown ({int(value)})")
    except (TypeError, ValueError):  # silent: not a valid value; the fallback stands in
        return "unspecified"


def _powerline_geometry(message: Any) -> PowerlineGeometry:
    if message is None:
        return PowerlineGeometry()
    plane = getattr(message, "projection_plane", None)
    return PowerlineGeometry(
        lines=[
            PowerlineLineGeometry(
                id=int(getattr(line, "id", 0)),
                position=_point3(getattr(getattr(line, "pose", None), "position", None)),
                projected_position=_point3(getattr(line, "projected_position", None)),
                in_field_of_view=bool(getattr(line, "in_field_of_view", False)),
            )
            for line in getattr(message, "lines", [])
        ],
        projection_plane=ProjectionPlane(
            point=_point3(getattr(plane, "point", None)),
            normal=_point3(getattr(plane, "normal", None)),
        ),
        source_timestamp=_ros_stamp_to_datetime(getattr(message, "stamp", None)),
    )

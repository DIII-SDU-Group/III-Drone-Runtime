"""Flight recorder status and recordings for the runtime API.

The Mission package's ``rosbag_recorder`` records every flight by itself, like
normal logging: one recording per flight segment (``manual``,
``custom-operation`` or the mission catalog id), a new one at every segment
change, stored as ``<artifact_root>/<YYYY-MM-DD>/<segment>/<YYYY-MM-DD_HH-MM-SSZ>/``
with a ``segment.yaml``. ``artifact_root`` is the profile's
``/home/iii/ws/flight-data/<profile>/rosbags`` (see ``flight_data``). Nothing
here starts or stops a recording; the runtime reports the recorder's status,
lists the recordings and, beside them, the PX4 log stager's state.
"""

from __future__ import annotations

import re
from datetime import datetime, timezone
from pathlib import Path
from threading import Lock
from time import monotonic
from typing import Any, Callable, Protocol

from iii_drone_contracts import (
    ActionStartResponse,
    CommandId,
    CommandRejection,
    CommandRequest,
    ErrorCode,
    EventSource,
    HandlerPermission,
    Px4LogStaging,
    RosbagDomainState,
    RosbagRecording,
)
from iii_drone_contracts.envelopes import Freshness, SourceAvailability

from ..ros_services import (
    ONBOARD_SERVICE_RESPONSE_TIMEOUT_SECONDS,
    create_reentrant_client,
    wait_for_service_response,
)

from .dispatch import DispatchRegistry
from .events import RuntimeEventLog
from .flight_data import free_space_bytes


class RosbagRecorderAdapter(Protocol):
    def status(self) -> dict[str, Any]:
        ...

    def list_recordings(self) -> list[dict[str, Any]]:
        ...


RECORDING_LISTING_TTL_SECONDS = 2.0

SEGMENT_FILE = "segment.yaml"
ROSBAG_METADATA_FILE = "metadata.yaml"

_DATE_DIRECTORY = re.compile(r"^\d{4}-\d{2}-\d{2}$")
_RECORDING_DIRECTORY = re.compile(r"^(\d{4}-\d{2}-\d{2})_(\d{2})-(\d{2})-(\d{2})Z$")

# The recorder's status response (iii_drone_interfaces/srv/GetRosbagRecordingStatus).
STATUS_FIELDS = (
    "recording",
    "segment",
    "recording_id",
    "output_dir",
    "artifact_root",
    "pid",
    "started_at",
    "start_reason",
    "flight_id",
    "airborne",
    "mission_active",
    "mission_id",
    "custom_operation_active",
    "topics",
    "size_bytes",
    "free_space_bytes",
    "error",
    "message",
)


class FilesystemRosbagRecorderAdapter:
    def __init__(
        self,
        storage_root: str | Path | None,
        *,
        listing_ttl_seconds: float = RECORDING_LISTING_TTL_SECONDS,
        clock: Callable[[], float] = monotonic,
    ):
        # The profile's flight-data rosbags directory; None when the runtime
        # profile has none (then only a root the recorder reports is listed).
        self.storage_root = Path(storage_root) if storage_root is not None else None
        self._listing_ttl_seconds = listing_ttl_seconds
        self._clock = clock
        self._listing_lock = Lock()
        self._listing: tuple[float, list[dict[str, Any]]] | None = None
        # recording_id -> (directory signature, row) of finished recordings
        self._finished: dict[str, tuple[tuple[int, tuple[str, ...]], dict[str, Any]]] = {}

    def status(self) -> dict[str, Any]:
        return {
            "recording": False,
            "artifact_root": str(self.storage_root) if self.storage_root is not None else None,
            "message": "rosbag recorder status service unavailable",
            "source_availability": "unavailable",
        }

    def list_recordings(self) -> list[dict[str, Any]]:
        # Mission state reads this on every vehicle-control refresh. Measuring
        # every file of every kept recording each time made the runtime API's
        # CPU grow with each recorded flight (135 recordings, 40 GB on the Pi
        # after the 2026-10 soaks). A finished recording (metadata.yaml
        # written) is measured and read once; one still being written is
        # measured again; the listing itself is reused for a short TTL.
        with self._listing_lock:
            now = self._clock()
            if self._listing is not None and now - self._listing[0] < self._listing_ttl_seconds:
                return [dict(row) for row in self._listing[1]]
            rows = self._list_recordings_locked()
            self._listing = (now, rows)
            return [dict(row) for row in rows]

    def _list_recordings_locked(self) -> list[dict[str, Any]]:
        rows: list[dict[str, Any]] = []
        if self.storage_root is None:
            return rows
        for path in _recording_directories(self.storage_root):
            row = self._recording_row(path)
            if row is not None:
                rows.append(row)
        present = {row["recording_id"] for row in rows}
        for recording_id in set(self._finished) - present:
            del self._finished[recording_id]
        # Newest first: the dated stamp sorts as text.
        rows.sort(key=lambda row: row["recording_id"].rsplit("/", 1)[-1], reverse=True)
        return rows

    def _recording_row(self, path: Path) -> dict[str, Any] | None:
        assert self.storage_root is not None
        recording_id = path.relative_to(self.storage_root).as_posix()
        try:
            # A finished recording is read again only when its directory
            # changes. The entry names catch a file added within the
            # filesystem's timestamp granularity, which leaves mtime unchanged.
            signature = (path.stat().st_mtime_ns, tuple(sorted(entry.name for entry in path.iterdir())))
        except OSError:
            return None
        cached = self._finished.get(recording_id)
        if cached is not None and cached[0] == signature:
            return cached[1]
        finished = ROSBAG_METADATA_FILE in signature[1]
        row = _recording_row(path, recording_id, finished=finished)
        if finished:
            self._finished[recording_id] = (signature, row)
        return row


class RosRosbagRecorderAdapter(FilesystemRosbagRecorderAdapter):
    def __init__(
        self,
        *,
        node_provider: Callable[[], Any | None],
        namespace: str = "/mission/rosbag_recorder",
        storage_root: str | Path | None,
    ):
        super().__init__(storage_root=storage_root)
        self.node_provider = node_provider
        self.namespace = namespace.rstrip("/")
        self._clients: dict[str, Any] = {}

    def status(self) -> dict[str, Any]:
        try:
            response = self._call("GetRosbagRecordingStatus", "recording_status")
        except Exception as exc:
            fallback = super().status()
            fallback["message"] = str(exc)
            return fallback
        result = _response_dict(response)
        self._follow_artifact_root(result.get("artifact_root"))
        return result

    def _follow_artifact_root(self, artifact_root: Any) -> None:
        if not isinstance(artifact_root, str) or not artifact_root.startswith("/"):
            return
        root = Path(artifact_root)
        if root != self.storage_root:
            with self._listing_lock:
                self.storage_root = root
                self._listing = None
                self._finished.clear()

    def _call(self, service_type_name: str, service_name: str) -> Any:
        try:
            from iii_drone_interfaces import srv as srv_module
        except Exception as exc:
            raise RuntimeError("ROS rosbag recorder services are unavailable") from exc
        node = self.node_provider()
        if node is None:
            raise RuntimeError("runtime ROS node is not available for rosbag recorder services")
        service_type = getattr(srv_module, service_type_name)
        fq_name = f"{self.namespace}/{service_name}"
        client = self._clients.get(fq_name)
        if client is None:
            client = create_reentrant_client(node, service_type, fq_name)
            self._clients[fq_name] = client
        if not client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f"rosbag recorder service unavailable: {fq_name}")
        return wait_for_service_response(
            client, service_type.Request(), timeout_sec=ONBOARD_SERVICE_RESPONSE_TIMEOUT_SECONDS, label=fq_name
        )


class RosbagController:
    def __init__(
        self,
        *,
        adapter: RosbagRecorderAdapter,
        critical_free_space_bytes: int = 1 << 30,
        now: Callable[[], datetime] = lambda: datetime.now(timezone.utc),
        px4_logs: Callable[[], Any] | None = None,
    ):
        self.adapter = adapter
        self.critical_free_space_bytes = critical_free_space_bytes
        self.now = now
        # The PX4 log stager's state (``Px4LogStagingState``), when it runs.
        self.px4_logs = px4_logs

    def status(self) -> dict[str, Any]:
        try:
            return self.adapter.status()
        except Exception as exc:
            return {
                "recording": False,
                "source_availability": "unavailable",
                "error": f"rosbag status unavailable: {exc}",
            }

    def recordings(self, status: dict[str, Any] | None = None) -> list[dict[str, Any]]:
        """The recordings, newest first; the one being written is marked."""
        if status is None:
            status = self.status()
        active = str(status.get("recording_id") or "") if status.get("recording") else ""
        rows = []
        for row in self.adapter.list_recordings():
            if active and row.get("recording_id") == active:
                row = {**row, "state": "recording"}
            rows.append(row)
        return rows

    def state(self) -> RosbagDomainState:
        status = self.status()
        availability = status.get("source_availability", "available")
        source_availability = (
            SourceAvailability.UNAVAILABLE
            if availability == "unavailable"
            else SourceAvailability.DEGRADED
            if availability == "degraded"
            else SourceAvailability.AVAILABLE
        )
        recording_error = status.get("error") or None
        if source_availability != SourceAvailability.AVAILABLE and not recording_error:
            recording_error = status.get("message") or "rosbag recorder unavailable"
        recording = bool(status.get("recording", False))
        started_at = (status.get("started_at") or None) if recording else None
        topics = status.get("topics")
        answered = source_availability == SourceAvailability.AVAILABLE
        storage_root = status.get("artifact_root") or _text(getattr(self.adapter, "storage_root", None))
        free_space = _optional_int(status.get("free_space_bytes"))
        if free_space is None:
            # The recorder did not report it: measure where it writes.
            free_space = free_space_bytes(storage_root)
        return RosbagDomainState(
            source_label="rosbag_recorder",
            freshness=Freshness.FRESH if answered else Freshness.STALE,
            source_availability=source_availability,
            latest={"status": {key: value for key, value in status.items() if key != "topics"}},
            recording=recording,
            segment=(status.get("segment") or None) if recording else None,
            recording_id=(status.get("recording_id") or None) if recording else None,
            output_dir=(status.get("output_dir") or None) if recording else None,
            storage_root=storage_root or None,
            started_at=started_at,
            duration_seconds=duration_seconds(started_at, self.now()),
            start_reason=(status.get("start_reason") or None) if recording else None,
            flight_id=status.get("flight_id") or None,
            airborne=_optional_bool(status, "airborne") if answered else None,
            mission_active=_optional_bool(status, "mission_active") if answered else None,
            mission_id=status.get("mission_id") or None,
            custom_operation_active=_optional_bool(status, "custom_operation_active") if answered else None,
            topic_count=len(topics) if recording and isinstance(topics, (list, tuple)) else None,
            size_bytes=_optional_int(status.get("size_bytes")) if recording else None,
            free_space_bytes=free_space,
            recording_error=recording_error,
            recordings=_recording_models(self.recordings(status)),
            px4_logs=self._px4_logs(),
        )

    def _px4_logs(self) -> Px4LogStaging | None:
        if self.px4_logs is None:
            return None
        try:
            value = self.px4_logs()
            if value is None:
                return None
            as_dict = getattr(value, "as_dict", None)
            return Px4LogStaging.model_validate(as_dict() if callable(as_dict) else value)
        except Exception:
            return None


def _recording_models(rows: list[dict[str, Any]]) -> list[RosbagRecording]:
    models = []
    for row in rows:
        try:
            models.append(RosbagRecording.model_validate(row))
        except Exception:
            continue
    return models


def recorder_healthy(state: RosbagDomainState) -> bool:
    """The recorder answered its status service and reports no error."""
    return state.source_availability == SourceAvailability.AVAILABLE and not state.recording_error


def recorder_detail(state: RosbagDomainState) -> str:
    if state.recording_error:
        return state.recording_error
    if state.recording:
        detail = f"recording {state.segment or 'unknown segment'}"
        if state.started_at:
            detail += f" since {state.started_at}"
        if state.start_reason:
            detail += f" ({state.start_reason})"
        return detail
    return "idle; records the next flight by itself"


class RosbagCommandHandlers:
    def __init__(self, *, controller: RosbagController, event_log: RuntimeEventLog):
        self.controller = controller
        self.event_log = event_log

    def register(self, registry: DispatchRegistry) -> None:
        registry.register_action(
            CommandId.ROSBAG_LIST.value,
            self.handle,
            permission=HandlerPermission.READ_ONLY,
            transport="rosbag_recorder",
            summary="List flight recordings",
        )

    def handle(self, request: CommandRequest) -> ActionStartResponse:
        try:
            if request.command_id == CommandId.ROSBAG_LIST.value:
                return self._ok(request, {"recordings": self.controller.recordings()})
        except Exception as exc:
            return self._reject(request, str(exc), ErrorCode.HANDLER_UNAVAILABLE)
        return self._reject(request, "unsupported rosbag command", ErrorCode.HANDLER_UNAVAILABLE)

    def _ok(self, request: CommandRequest, result: dict[str, Any]) -> ActionStartResponse:
        return ActionStartResponse(
            request_id=request.request_id,
            command_id=request.command_id,
            accepted=True,
            started=False,
            result=result,
        )

    def _reject(self, request: CommandRequest, reason: str, code: ErrorCode) -> ActionStartResponse:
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
                code=code,
                message=reason,
                request_id=request.request_id,
                command_id=request.command_id,
                retryable=code != ErrorCode.FORBIDDEN,
            ),
        )


def _recording_directories(root: Path) -> list[Path]:
    """``<root>/<YYYY-MM-DD>/<segment>/<stamp>/`` directories."""
    directories: list[Path] = []
    try:
        dates = [path for path in root.iterdir() if path.is_dir() and _DATE_DIRECTORY.match(path.name)]
    except OSError:
        return []
    for date in dates:
        try:
            segments = [path for path in date.iterdir() if path.is_dir()]
        except OSError:
            continue
        for segment in segments:
            try:
                directories.extend(path for path in segment.iterdir() if path.is_dir())
            except OSError:
                continue
    return directories


def _recording_row(path: Path, recording_id: str, *, finished: bool) -> dict[str, Any]:
    date, segment, stamp = recording_id.split("/")
    info = _read_segment_file(path / SEGMENT_FILE)
    topics = info.get("topics")
    return {
        "recording_id": recording_id,
        "date": date,
        "segment": _text(info.get("segment")) or segment,
        "path": str(path),
        "state": "finished" if finished else "incomplete",
        "started_at": _text(info.get("started_at")) or _stamp_to_iso(stamp),
        "start_reason": _text(info.get("start_reason")),
        "ended_at": _text(info.get("ended_at")),
        "end_reason": _text(info.get("end_reason")),
        "flight_id": _text(info.get("flight_id")),
        "mission_id": _text(info.get("mission_id")),
        "profile": _text(info.get("profile")),
        "topic_count": len(topics) if isinstance(topics, list) else None,
        "size_bytes": _directory_size(path),
    }


def _read_segment_file(path: Path) -> dict[str, Any]:
    try:
        import yaml

        with path.open("r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
    except Exception:
        return {}
    return data if isinstance(data, dict) else {}


def _directory_size(path: Path) -> int:
    size = 0
    for file in path.rglob("*"):
        try:
            if file.is_file():
                size += file.stat().st_size
        except OSError:
            continue
    return size


def _text(value: Any) -> str | None:
    if value is None:
        return None
    # YAML reads an unquoted ISO time as a datetime.
    if isinstance(value, datetime):
        if value.tzinfo is None:
            value = value.replace(tzinfo=timezone.utc)
        return value.astimezone(timezone.utc).isoformat().replace("+00:00", "Z")
    text = str(value).strip()
    return text or None


def _stamp_to_iso(stamp: str) -> str | None:
    match = _RECORDING_DIRECTORY.match(stamp)
    if match is None:
        return None
    date, hour, minute, second = match.groups()
    return f"{date}T{hour}:{minute}:{second}Z"


def _optional_bool(status: dict[str, Any], name: str) -> bool | None:
    value = status.get(name)
    return value if isinstance(value, bool) else None


def _optional_int(value: Any) -> int | None:
    if value is None:
        return None
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def _response_dict(response: Any) -> dict[str, Any]:
    fields = getattr(response, "__slots__", None) or []
    if fields:
        result = {field.lstrip("_"): getattr(response, field.lstrip("_"), getattr(response, field, None)) for field in fields}
    else:
        result = {name: getattr(response, name) for name in STATUS_FIELDS if hasattr(response, name)}
    if "topics" in result and result["topics"] is not None:
        result["topics"] = [str(topic) for topic in result["topics"]]
    return result


def parse_utc_time(value: str | None) -> datetime | None:
    """An ISO 8601 UTC time from the recorder, or None.

    The recorder reports UTC. A time with an explicit offset (``Z`` or
    ``+00:00``) is converted; an extended ISO time without one is UTC by the
    recorder's contract. The old recorder's compact local-time form
    (``20261201_141502``) was read as UTC here and gave durations off by the
    UTC offset; anything that is not extended ISO 8601 is now refused.
    """
    if not value:
        return None
    text = value.strip()
    if not re.match(r"^\d{4}-\d{2}-\d{2}[T ]\d{2}:\d{2}", text):
        return None
    try:
        parsed = datetime.fromisoformat(text.replace("Z", "+00:00").replace("z", "+00:00"))
    except ValueError:
        return None
    if parsed.tzinfo is None:
        return parsed.replace(tzinfo=timezone.utc)
    return parsed.astimezone(timezone.utc)


def duration_seconds(started_at: str | None, now: datetime) -> float | None:
    started = parse_utc_time(started_at)
    if started is None:
        return None
    if now.tzinfo is None:
        now = now.replace(tzinfo=timezone.utc)
    return max(0.0, (now - started).total_seconds())


def register_rosbag_command_handlers(
    registry: DispatchRegistry,
    *,
    controller: RosbagController,
    event_log: RuntimeEventLog,
) -> RosbagCommandHandlers:
    handlers = RosbagCommandHandlers(controller=controller, event_log=event_log)
    handlers.register(registry)
    return handlers

"""The runtime host's flight data tree, read for the operator.

The system daemon owns flight data (``docs/flight-data.md`` in the
workspace): it opens and closes flights, records them, downloads PX4's logs
into them and applies retention. The Runtime API only reads the tree::

    <root>/<profile>/<UTC date>/<flight id>/
        flight.yaml       the record, rewritten atomically as things happen
        timeline.jsonl    append-only events, one JSON object per line
        rosbag/           the flight's bag
        px4/<UTC start>Z.ulg
        logs/<node>/output.log, logs/journal/*.log

The flight id is the folder name, the flight's UTC start
``YYYY-MM-DD_HH-MM-SSZ`` (``_2``, ``_3`` on a clash). ``<root>`` is
``/home/iii/ws/flight-data`` and ``<profile>`` the runtime profile; both come
from the daemon's status when it reports them.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
from threading import Lock
from time import monotonic
from typing import Any, Callable, Iterable

from iii_drone_contracts import (
    FlightPx4Log,
    FlightSegment,
    FlightSummary,
    FlightTimeline,
    FlightTimelineEvent,
)

FLIGHT_DATA_ROOT = "/home/iii/ws/flight-data"
FLIGHT_FILE = "flight.yaml"
TIMELINE_FILE = "timeline.jsonl"
ROSBAG_DIRECTORY = "rosbag"
LOGS_DIRECTORY = "logs"

FLIGHT_ID = re.compile(r"^(\d{4}-\d{2}-\d{2})_(\d{2})-(\d{2})-(\d{2})Z(?:_(\d+))?$")
_DATE_DIRECTORY = re.compile(r"^\d{4}-\d{2}-\d{2}$")

# A listing is reused this long; a closed flight is measured again only when
# its folders change (sizing every flight each time made the API's CPU grow
# with every kept flight).
FLIGHT_LISTING_TTL_SECONDS = 5.0

# Runtime profile -> flight-data folder.
_PROFILE_DIRECTORIES = {
    "sim": "sim",
    "simulation": "sim",
    "hil": "hil",
    "opti_track": "opti_track",
    "real": "real",
}


def profile_directory_name(profile: str | None) -> str | None:
    """The flight-data folder of a runtime profile; None for an unknown one."""
    return _PROFILE_DIRECTORIES.get((profile or "").strip().lower())


def valid_flight_id(flight_id: str) -> bool:
    return bool(FLIGHT_ID.match(flight_id or ""))


def flight_id_start(flight_id: str) -> str | None:
    """The ISO 8601 UTC start a flight id names."""
    match = FLIGHT_ID.match(flight_id or "")
    if match is None:
        return None
    date, hour, minute, second, _clash = match.groups()
    return f"{date}T{hour}:{minute}:{second}Z"


def _flight_order(flight_id: str) -> tuple[str, int]:
    match = FLIGHT_ID.match(flight_id)
    if match is None:
        return (flight_id, 0)
    clash = match.group(5)
    return (flight_id.split("Z", 1)[0], int(clash) if clash else 1)


def parse_utc(value: Any) -> datetime | None:
    """An ISO 8601 time (UTC when it carries no offset), or None."""
    if value is None:
        return None
    if isinstance(value, datetime):
        parsed = value
    else:
        text = str(value).strip()
        if not re.match(r"^\d{4}-\d{2}-\d{2}[T ]\d{2}:\d{2}", text):
            return None
        try:
            parsed = datetime.fromisoformat(text.replace("Z", "+00:00").replace("z", "+00:00"))
        except ValueError:  # silent: not a valid value; the fallback stands in
            return None
    if parsed.tzinfo is None:
        return parsed.replace(tzinfo=timezone.utc)
    return parsed.astimezone(timezone.utc)


def iso_utc(value: Any) -> str | None:
    """``value`` as ISO 8601 UTC text (YAML reads an unquoted time as a datetime)."""
    if value is None:
        return None
    if isinstance(value, datetime):
        parsed = parse_utc(value)
        return parsed.isoformat().replace("+00:00", "Z") if parsed else None
    text = str(value).strip()
    return text or None


def _seconds_between(start: str | None, end: str | None) -> float | None:
    started, ended = parse_utc(start), parse_utc(end)
    if started is None or ended is None:
        return None
    return max(0.0, (ended - started).total_seconds())


def _read_flight_file(path: Path) -> dict[str, Any]:
    try:
        import yaml

        with path.open("r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
    except Exception:  # silent: not installed in this environment; the fallback stands in
        return {}
    return data if isinstance(data, dict) else {}


def directory_size(path: Path) -> int:
    """Bytes of every file below ``path`` (symlinks not followed)."""
    total = 0
    stack = [path]
    while stack:
        current = stack.pop()
        try:
            with os.scandir(current) as entries:
                for entry in entries:
                    try:
                        if entry.is_dir(follow_symlinks=False):
                            stack.append(Path(entry.path))
                        elif entry.is_file(follow_symlinks=False):
                            total += entry.stat(follow_symlinks=False).st_size
                    except OSError:
                        continue
        except OSError:
            continue
    return total


def _int(value: Any) -> int | None:
    if value is None or isinstance(value, bool):
        return None
    try:
        return int(value)
    except (TypeError, ValueError):  # silent: not a valid value; the fallback stands in
        return None


def _float(value: Any, default: float = 0.0) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):  # silent: not a valid value; the fallback stands in
        return default


def _text(value: Any) -> str | None:
    if value is None:
        return None
    text = str(value).strip()
    return text or None


def _px4_logs(value: Any) -> list[FlightPx4Log]:
    logs: list[FlightPx4Log] = []
    if not isinstance(value, list):
        return logs
    for item in value:
        if not isinstance(item, dict) or not item.get("file"):
            continue
        try:
            logs.append(
                FlightPx4Log(
                    file=str(item["file"]),
                    size=_int(item.get("size")),
                    state=str(item.get("state") or "pending"),
                )
            )
        except Exception:
            continue
    return logs


class FlightTree:
    """The flights of one profile, newest first, from their ``flight.yaml``."""

    def __init__(
        self,
        *,
        root: str | os.PathLike[str] = FLIGHT_DATA_ROOT,
        profile: str | None = None,
        listing_ttl_seconds: float = FLIGHT_LISTING_TTL_SECONDS,
        clock: Callable[[], float] = monotonic,
    ):
        self._lock = Lock()
        self._root = Path(root)
        self._profile = profile_directory_name(profile) or (profile or None)
        self._ttl = listing_ttl_seconds
        self._clock = clock
        self._listing: tuple[float, list[dict[str, Any]]] | None = None
        # flight id -> (folder signature, row) of measured flights
        self._measured: dict[str, tuple[tuple, dict[str, Any]]] = {}

    # -- where -----------------------------------------------------------------

    def locate(self, *, root: str | None, profile: str | None) -> None:
        """Follow the root and profile the daemon reports."""
        new_root = Path(root) if root else self._root
        new_profile = profile_directory_name(profile) or (profile or None) or self._profile
        with self._lock:
            if new_root != self._root or new_profile != self._profile:
                self._root = new_root
                self._profile = new_profile
                self._listing = None
                self._measured.clear()

    @property
    def profile_root(self) -> Path | None:
        with self._lock:
            if not self._profile:
                return None
            return self._root / self._profile

    def flight_directory(self, flight_id: str) -> Path | None:
        """``<root>/<profile>/<date>/<flight id>``; None for an invalid id."""
        match = FLIGHT_ID.match(flight_id or "")
        profile_root = self.profile_root
        if match is None or profile_root is None:
            return None
        return profile_root / match.group(1) / flight_id

    # -- listing ---------------------------------------------------------------

    def list_flights(self, *, open_flight_id: str | None = None) -> list[FlightSummary]:
        """Every flight, newest first; the daemon's open flight is marked open.

        Without the daemon's word (``open_flight_id`` None) the newest flight
        that has no end and no next flight counts as open.
        """
        with self._lock:
            now = self._clock()
            if self._listing is None or now - self._listing[0] >= self._ttl:
                self._listing = (now, self._scan_locked())
            rows = self._listing[1]
        return [self._summary(row, open_flight_id, newest=index == 0) for index, row in enumerate(rows)]

    def find(self, flight_id: str, *, open_flight_id: str | None = None) -> FlightSummary | None:
        for summary in self.list_flights(open_flight_id=open_flight_id):
            if summary.id == flight_id:
                return summary
        directory = self.flight_directory(flight_id)
        if directory is None or not directory.is_dir():
            return None
        # Opened since the last listing.
        with self._lock:
            self._listing = None
        for summary in self.list_flights(open_flight_id=open_flight_id):
            if summary.id == flight_id:
                return summary
        return None

    def _scan_locked(self) -> list[dict[str, Any]]:
        if not self._profile:
            return []
        profile_root = self._root / self._profile
        try:
            dates = [path for path in profile_root.iterdir() if path.is_dir() and _DATE_DIRECTORY.match(path.name)]
        except OSError:  # silent: absent or unreadable; the fallback stands in
            return []
        rows: list[dict[str, Any]] = []
        seen: set[str] = set()
        for date in dates:
            try:
                flights = [path for path in date.iterdir() if path.is_dir() and FLIGHT_ID.match(path.name)]
            except OSError:
                continue
            for flight in flights:
                row = self._measure_locked(flight)
                if row is not None:
                    rows.append(row)
                    seen.add(flight.name)
        for flight_id in set(self._measured) - seen:
            del self._measured[flight_id]
        rows.sort(key=lambda row: _flight_order(row["id"]), reverse=True)
        return rows

    def _measure_locked(self, directory: Path) -> dict[str, Any] | None:
        try:
            bags = _bag_directories(directory)
            signature = tuple(
                _mtime(path)
                for path in (
                    directory,
                    directory / FLIGHT_FILE,
                    *bags,
                    directory / "px4",
                    directory / LOGS_DIRECTORY,
                )
            )
        except OSError:  # silent: absent or unreadable; the fallback stands in
            return None
        cached = self._measured.get(directory.name)
        if cached is not None and cached[0] == signature and _settled(cached[1]["record"]):
            return cached[1]
        record = _read_flight_file(directory / FLIGHT_FILE)
        # Every bag folder: a recorder restart continues in rosbag_2, ...
        rosbag_size = sum(directory_size(bag) for bag in bags) if bags else None
        row = {
            "id": directory.name,
            "date": directory.parent.name,
            "path": str(directory),
            "record": record,
            "rosbag_size_bytes": rosbag_size,
            "size_bytes": directory_size(directory),
        }
        self._measured[directory.name] = (signature, row)
        return row

    def _summary(self, row: dict[str, Any], open_flight_id: str | None, *, newest: bool) -> FlightSummary:
        record = row["record"]
        ended_at = iso_utc(record.get("ended_at"))
        if open_flight_id is not None:
            is_open = row["id"] == open_flight_id
        else:
            is_open = newest and ended_at is None and not record.get("next")
        flown = record.get("flown")
        rosbag = record.get("rosbag") if isinstance(record.get("rosbag"), dict) else {}
        rosbag_size = row["rosbag_size_bytes"]
        if rosbag_size is None:
            rosbag_size = _int(rosbag.get("size_bytes"))
        missions = record.get("missions")
        return FlightSummary(
            id=row["id"],
            profile=_text(record.get("profile")) or self._profile,
            date=row["date"],
            path=row["path"],
            started_at=iso_utc(record.get("started_at")) or flight_id_start(row["id"]),
            start_reason=_text(record.get("start_reason")),
            ended_at=ended_at,
            end_reason=_text(record.get("end_reason")),
            open=is_open,
            cut_off=not is_open and ended_at is None,
            flown=flown if isinstance(flown, bool) else None,
            takeoffs=_int(record.get("takeoffs")) or 0,
            airborne_seconds=_float(record.get("airborne_seconds")),
            missions=[str(item) for item in missions] if isinstance(missions, list) else [],
            custom_operations=_int(record.get("custom_operations")) or 0,
            px4_logs=_px4_logs(record.get("px4_logs")),
            rosbag_size_bytes=rosbag_size,
            size_bytes=row["size_bytes"],
        )

    # -- one flight ------------------------------------------------------------

    def timeline(
        self,
        flight_id: str,
        *,
        open_flight_id: str | None = None,
    ) -> FlightTimeline | None:
        """The flight's events and segments; None when there is no such flight."""
        summary = self.find(flight_id, open_flight_id=open_flight_id)
        directory = self.flight_directory(flight_id)
        if summary is None or directory is None:
            return None
        events, unreadable = read_timeline(directory / TIMELINE_FILE)
        return FlightTimeline(
            flight=summary,
            events=events,
            segments=derive_segments(events, summary),
            unreadable_lines=unreadable,
        )


def _settled(record: dict[str, Any]) -> bool:
    """A flight that ended, or that a next flight followed: its bag no longer
    grows, so its size changes only with its folders (PX4 logs arriving)."""
    return bool(record.get("ended_at") or record.get("next"))


def _bag_directories(flight: Path) -> list[Path]:
    """``rosbag``, ``rosbag_2``, ... of a flight."""
    pattern = re.compile(rf"{re.escape(ROSBAG_DIRECTORY)}(_\d+)?")
    return sorted(entry for entry in flight.iterdir() if entry.is_dir() and pattern.fullmatch(entry.name))


def _mtime(path: Path) -> int:
    try:
        return path.stat().st_mtime_ns
    except FileNotFoundError:  # silent: absent or unreadable; the fallback stands in
        return 0


def read_timeline(path: Path) -> tuple[list[FlightTimelineEvent], int]:
    """``timeline.jsonl``'s events in file order and the count of bad lines.

    A line still being written (no newline yet, or cut by a power loss) does
    not parse and is counted, not raised.
    """
    events: list[FlightTimelineEvent] = []
    unreadable = 0
    try:
        handle = path.open("r", encoding="utf-8", errors="replace")
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return events, 0
    with handle:
        for line in handle:
            text = line.strip()
            if not text:
                continue
            try:
                data = json.loads(text)
            except ValueError:
                unreadable += 1
                continue
            if not isinstance(data, dict) or not isinstance(data.get("event"), str):
                unreadable += 1
                continue
            fields = {key: value for key, value in data.items() if key not in ("t", "event")}
            events.append(FlightTimelineEvent(t=iso_utc(data.get("t")), event=data["event"], fields=fields))
    return events, unreadable


def derive_segments(
    events: Iterable[FlightTimelineEvent],
    flight: FlightSummary,
) -> list[FlightSegment]:
    """The flight's segments from its timeline.

    Ground before the first arm; each airborne stretch (takeoff to landing);
    each mission run (``mission_started`` to ``mission_ended``); each custom
    operation. A stretch the timeline never ends ends with the flight, or is
    still running (no end) in the open flight.
    """
    events = list(events)
    start = next((event.t for event in events if event.event == "flight_opened" and event.t), None)
    start = start or flight.started_at
    closed = next((event.t for event in reversed(events) if event.event == "flight_closed" and event.t), None)
    end = flight.ended_at or closed
    if end is None and not flight.open:
        # Cut off: the last thing the timeline saw.
        end = next((event.t for event in reversed(events) if event.t), None)

    segments: list[FlightSegment] = []

    def add(kind: str, label: str, seg_start: str | None, seg_end: str | None, details: dict[str, Any]) -> None:
        segments.append(
            FlightSegment(
                kind=kind,  # type: ignore[arg-type]
                label=label,
                start=seg_start,
                end=seg_end,
                duration_seconds=_seconds_between(seg_start, seg_end),
                details=details,
            )
        )

    first_arm = next((event.t for event in events if event.event == "armed"), None)
    if start is not None:
        ground_end = first_arm or end
        details: dict[str, Any] = {} if first_arm else {"armed": False}
        add("ground", "Ground before first arm" if first_arm else "Ground (never armed)", start, ground_end, details)

    takeoff_at: str | None = None
    airborne_count = 0
    mission: tuple[str | None, str | None] | None = None  # (start, mission id)
    operation: tuple[str | None, str | None] | None = None  # (start, operation id)
    for event in events:
        name = event.event
        if name == "takeoff" and takeoff_at is None:
            takeoff_at = event.t or start
        elif name == "landed" and takeoff_at is not None:
            airborne_count += 1
            add("airborne", f"Airborne {airborne_count}", takeoff_at, event.t, {})
            takeoff_at = None
        elif name == "mission_started":
            if mission is not None:
                _add_mission(add, mission, event.t, {"ended_by": "next mission"})
            mission = (event.t, _text(event.fields.get("mission_id")))
        elif name == "mission_ended" and mission is not None:
            details = {"result": event.fields["result"]} if event.fields.get("result") is not None else {}
            _add_mission(add, mission, event.t, details)
            mission = None
        elif name == "custom_operation_started":
            if operation is not None:
                _add_operation(add, operation, event.t, {"ended_by": "next custom operation"})
            operation = (event.t, _text(event.fields.get("operation_id")))
        elif name == "custom_operation_ended" and operation is not None:
            _add_operation(add, operation, event.t, {})
            operation = None

    unfinished = {"ended_by": "flight end"} if end is not None else {"running": True}
    if takeoff_at is not None:
        airborne_count += 1
        add("airborne", f"Airborne {airborne_count}", takeoff_at, end, dict(unfinished))
    if mission is not None:
        _add_mission(add, mission, end, dict(unfinished))
    if operation is not None:
        _add_operation(add, operation, end, dict(unfinished))

    order = {"ground": 0, "airborne": 1, "mission": 2, "custom_operation": 3}
    segments.sort(key=lambda segment: (parse_utc(segment.start) or datetime.max.replace(tzinfo=timezone.utc), order[segment.kind]))
    return segments


def _add_mission(add, mission: tuple[str | None, str | None], end: str | None, details: dict[str, Any]) -> None:
    started, mission_id = mission
    add("mission", f"Mission {mission_id or 'unknown'}", started, end, {"mission_id": mission_id, **details})


def _add_operation(add, operation: tuple[str | None, str | None], end: str | None, details: dict[str, Any]) -> None:
    started, operation_id = operation
    add(
        "custom_operation",
        f"Custom operation {operation_id or 'unknown'}",
        started,
        end,
        {"operation_id": operation_id, **details},
    )

"""Stage PX4's flight logs on the runtime host, sorted by profile.

The runtime is the only place PX4 logs are fetched from the flight controller;
the CLI lists and pulls the staged files. PX4 logs with ``SDLOG_MODE`` 1 (from
boot until disarm, then from arm until disarm), so a flight's log is closed at
disarm.

The stager downloads only while the aircraft is disarmed and the III system
is stopped: III is the only user of the Pi's Ethernet link to PX4 that a
download (about 850 kB/s: some 35 s for 30 MB) would starve, and on the
aircraft profiles III stops by itself after a flight (``iii_lifecycle``). A
back-sync pass over the Runtime API's own MAVSDK connection starts on
entering that state from either side (III stops while disarmed, or the
aircraft disarms while III is stopped) and once on (re)connecting to PX4 when
already in it. It lists PX4's logs and downloads every closed log that is not
staged anywhere in the flight-data tree yet, newest first (so the flight that
just ended comes first), one log at a time, to::

    /home/iii/ws/flight-data/<profile>/px4-logs/<UTC date>/<UTC start>Z.ulg

named from the log entry's date like ``iii px4 log pull`` names its copies (a
date before 2000 means PX4 had no clock: ``undated/log_id<id>_<size>.ulg``).
A log is staged when a ``.ulg`` of its name and size exists under any
``<root>/*/px4-logs/``, so it is never staged twice under two profiles.

Which profile a log belongs to is decided from evidence (``sort_log``): a log
recorded since this runtime first connected to PX4 belongs to this runtime's
profile; an older one belongs to the profile whose flight recordings started
within the log's span (its start up to the next log's start); without such a
recording, or with recordings of several profiles, and for undated logs, it
goes to ``unknown``. The decision and its reason are an operator event.

Rules:

- nothing is downloaded while armed, while III is not stopped (running,
  starting, stopping or unknown) or within ``SETTLE_SECONDS`` of either
  changing or of connecting; arming or III starting cancels the download and
  pauses the backlog, which resumes on the next pass. A III start is never
  held up by a download: it cancels it and PX4 finishes sending it meanwhile;
- MAVSDK (v3.17.4) cannot stop a download once started: closing the stream
  only stops the progress reports, and its LogFiles core keeps requesting the
  rest of the log from PX4 (which serves it, armed or not) until it is
  complete. A cancelled download's partial file is therefore moved aside to
  ``<name>.part.cancelled``, watched until PX4 stops sending, then deleted;
  no new download starts meanwhile, since a second download in the same
  ``mavsdk_server`` would cross the first one's retries. A new connection
  (a new ``mavsdk_server``) ends any such transfer and partial files left
  behind are deleted then;
- a log still being written (PX4's log from boot, before the first arm) grows
  between two listings and is not taken;
- a download goes to ``<name>.part`` and is renamed once its size equals the
  entry's;
- the stager and the PX4 clock keeper's shell use share one lock, held for
  each listing and each download only, so the keeper gets its turn between
  logs;
- failures are recorded and reported and never end the PX4 connection or touch
  anything flight-related.
"""

from __future__ import annotations

import asyncio
import bisect
import contextlib
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import os
from pathlib import Path
import re
import threading
import time
from typing import Any, Callable, Literal

from .flight_data import PX4_LOGS, ROSBAGS, profile_directory_name

# No download starts within this long of an arm or III state change (a
# disarm gives PX4 time to close the log) or of connecting.
SETTLE_SECONDS = 10.0
# A log whose size and date held still across this long is closed.
STABLE_SECONDS = 3.0
STABLE_CHECKS = 3
POLL_SECONDS = 0.5
LIST_TIMEOUT_SECONDS = 30.0
# A download slower than this (the Pi's link does about 850 kB/s) has stalled.
MIN_DOWNLOAD_RATE_BPS = 50_000.0
DOWNLOAD_TIMEOUT_MARGIN_SECONDS = 60.0
# A cancelled download has finished in the background once its file stopped
# growing this long at full size, or this long at any size.
DRAIN_QUIET_SECONDS = 5.0
DRAIN_STALL_SECONDS = 30.0
PART_SUFFIX = ".part"
CANCELLED_SUFFIX = ".cancelled"
UNKNOWN_PROFILE = "unknown"

Phase = Literal[
    "disabled",
    "idle",
    "waiting_for_disarm",
    "waiting_for_iii_stop",
    "waiting_for_log_close",
    "downloading",
    "draining",
]
# Why nothing may be downloaded now: (phase, detail).
_Closed = tuple[Phase, str]

_DATE_DIRECTORY = re.compile(r"^\d{4}-\d{2}-\d{2}$")
_RECORDING_DIRECTORY = re.compile(r"^(\d{4})-(\d{2})-(\d{2})_(\d{2})-(\d{2})-(\d{2})Z$")


@dataclass(frozen=True)
class Px4LogEntry:
    """A PX4 log as MAVSDK lists it; named like ``iii px4 log``'s ``LogEntry``."""

    id: int
    date: str
    size: int

    @classmethod
    def from_mavsdk(cls, entry: Any) -> "Px4LogEntry":
        return cls(int(entry.id), str(entry.date), int(entry.size_bytes))

    @property
    def when(self) -> datetime | None:
        try:
            value = datetime.fromisoformat(self.date.replace("Z", "+00:00"))
        except ValueError:
            return None
        if value.year < 2000:
            return None
        if value.tzinfo is None:
            value = value.replace(tzinfo=timezone.utc)
        return value.astimezone(timezone.utc)

    @property
    def file_name(self) -> str:
        when = self.when
        if when is None:
            return f"log_id{self.id}_{self.size}.ulg"
        return when.strftime("%Y-%m-%d_%H-%M-%SZ") + ".ulg"

    @property
    def relative_path(self) -> Path:
        """One folder per UTC day; ``undated`` without a date."""
        when = self.when
        return Path(when.strftime("%Y-%m-%d") if when else "undated") / self.file_name


def chronological(entry: Px4LogEntry) -> tuple[int, datetime, int]:
    """Undated logs first, then by date; PX4 reuses ids, so ids only break ties."""
    when = entry.when
    if when is None:
        return (0, datetime.min.replace(tzinfo=timezone.utc), entry.id)
    return (1, when, entry.id)


# -- the flight-data tree ------------------------------------------------------


def _subdirectories(path: Path) -> list[Path]:
    try:
        return [child for child in path.iterdir() if child.is_dir()]
    except OSError:
        return []


def staged_index(root: Path) -> set[tuple[str, int]]:
    """(name, size) of every ``.ulg`` under ``<root>/*/px4-logs/``."""
    staged: set[tuple[str, int]] = set()
    for profile in _subdirectories(root):
        for path in (profile / PX4_LOGS).rglob("*.ulg"):
            try:
                staged.add((path.name, path.stat().st_size))
            except OSError:
                continue
    return staged


@dataclass(frozen=True)
class RecordingEvidence:
    profile: str
    # <profile>/<date>/<segment>/<stamp>
    recording_id: str
    started_at: datetime


class RosbagEvidenceIndex:
    """Flight recordings under ``<root>/<profile>/rosbags/``, by start time.

    Built once per back-sync pass from directory names only: a recording's
    directory is its UTC start (``<YYYY-MM-DD_HH-MM-SSZ>``, the recorder's
    ``started_at``) and its first level is its profile. ``segment.yaml`` is
    read only for a directory whose name is not a start time, so the scan
    costs a few directory listings however many recordings there are.
    """

    def __init__(self, root: Path):
        rows: list[RecordingEvidence] = []
        for profile_path in _subdirectories(root):
            profile = profile_directory_name(profile_path.name)
            if profile is None or profile != profile_path.name:
                continue
            for date in _subdirectories(profile_path / ROSBAGS):
                if not _DATE_DIRECTORY.match(date.name):
                    continue
                for segment in _subdirectories(date):
                    for recording in _subdirectories(segment):
                        started = _stamp_time(recording.name) or _segment_started_at(recording)
                        if started is None:
                            continue
                        rows.append(
                            RecordingEvidence(
                                profile,
                                f"{profile}/{date.name}/{segment.name}/{recording.name}",
                                started,
                            )
                        )
        rows.sort(key=lambda row: row.started_at)
        self._rows = rows
        self._starts = [row.started_at for row in rows]

    def __len__(self) -> int:
        return len(self._rows)

    def within(self, start: datetime, end: datetime | None) -> list[RecordingEvidence]:
        """Recordings that started in ``[start, end)`` (``end`` None: open)."""
        low = bisect.bisect_left(self._starts, start)
        high = len(self._rows) if end is None else bisect.bisect_left(self._starts, end)
        return self._rows[low:high]


def _stamp_time(name: str) -> datetime | None:
    match = _RECORDING_DIRECTORY.match(name)
    if match is None:
        return None
    try:
        return datetime(*(int(part) for part in match.groups()), tzinfo=timezone.utc)
    except ValueError:
        return None


def _segment_started_at(recording: Path) -> datetime | None:
    try:
        import yaml

        with (recording / "segment.yaml").open("r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
    except Exception:
        return None
    value = data.get("started_at") if isinstance(data, dict) else None
    if isinstance(value, datetime):
        return value if value.tzinfo else value.replace(tzinfo=timezone.utc)
    if not isinstance(value, str):
        return None
    try:
        parsed = datetime.fromisoformat(value.strip().replace("Z", "+00:00"))
    except ValueError:
        return None
    return parsed if parsed.tzinfo else parsed.replace(tzinfo=timezone.utc)


def sort_log(
    entry: Px4LogEntry,
    *,
    next_start: datetime | None,
    own_profile: str,
    session_start: datetime | None,
    evidence: Callable[[], RosbagEvidenceIndex],
) -> tuple[str, str]:
    """The profile a log belongs to and why."""
    start = entry.when
    if start is None:
        return UNKNOWN_PROFILE, "undated (PX4 had no clock)"
    if session_start is not None and start >= session_start:
        return own_profile, "recorded in this runtime session"
    hits = evidence().within(start, next_start)
    profiles = sorted({hit.profile for hit in hits})
    if len(profiles) == 1:
        return profiles[0], f"rosbag evidence {hits[0].recording_id}"
    if not profiles:
        return UNKNOWN_PROFILE, "no rosbag evidence"
    return UNKNOWN_PROFILE, "conflicting rosbag evidence: " + ", ".join(profiles)


def _next_starts(entries: list[Px4LogEntry]) -> Callable[[Px4LogEntry], datetime | None]:
    """A log spans from its start to the next log's start (open for the newest)."""
    starts = sorted({when for when in (entry.when for entry in entries) if when is not None})

    def next_start(entry: Px4LogEntry) -> datetime | None:
        when = entry.when
        if when is None:
            return None
        index = bisect.bisect_right(starts, when)
        return starts[index] if index < len(starts) else None

    return next_start


# -- state -----------------------------------------------------------------------


@dataclass(frozen=True)
class Px4LogStagingState:
    enabled: bool
    state: Phase
    detail: str
    # This runtime profile's px4-logs directory.
    directory: str | None = None
    # The log being downloaded, relative to its profile's px4-logs directory.
    current_file: str | None = None
    current_profile: str | None = None
    current_size_bytes: int | None = None
    progress: float | None = None
    # Closed PX4 logs not staged yet (as of the last listing).
    pending_count: int | None = None
    # Logs staged since the runtime started.
    staged_count: int = 0
    last_staged_file: str | None = None
    last_staged_size_bytes: int | None = None
    last_staged_at: str | None = None
    last_error: str | None = None
    last_error_at: str | None = None

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class _Drain:
    """A cancelled download PX4 is still sending (MAVSDK cannot stop it)."""

    path: Path
    expected_size: int
    size: int
    last_growth: float
    deadline: float


class _GateClosed(Exception):
    """The vehicle armed or III left the stopped state: stop this pass."""


class Px4LogStager:
    """Runs beside the PX4 adapter's telemetry on its MAVSDK connection."""

    def __init__(
        self,
        *,
        root: str | os.PathLike[str],
        profile: str | None,
        event: Callable[[str, str], None] | None = None,
        iii_state: Callable[[], str | None] | None = None,
        settle_seconds: float = SETTLE_SECONDS,
        stable_seconds: float = STABLE_SECONDS,
        stable_checks: int = STABLE_CHECKS,
        poll_seconds: float = POLL_SECONDS,
        list_timeout_seconds: float = LIST_TIMEOUT_SECONDS,
        drain_quiet_seconds: float = DRAIN_QUIET_SECONDS,
        drain_stall_seconds: float = DRAIN_STALL_SECONDS,
        wall_clock: Callable[[], float] = time.time,
        monotonic: Callable[[], float] = time.monotonic,
    ):
        self.root = Path(root)
        self.profile = profile_directory_name(profile)
        self.directory = self.root / self.profile / PX4_LOGS if self.profile else None
        self._event = event
        # running | stopped | transition | unknown; None: III is not on this
        # host (always stopped).
        self._iii_state = iii_state
        self._settle_seconds = settle_seconds
        self._stable_seconds = stable_seconds
        self._stable_checks = max(1, stable_checks)
        self._poll = poll_seconds
        self._list_timeout = list_timeout_seconds
        self._drain_quiet = drain_quiet_seconds
        self._drain_stall = drain_stall_seconds
        self._wall = wall_clock
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._phase: Phase = "idle" if self.enabled else "disabled"
        self._detail = (
            "waiting for the PX4 link"
            if self.enabled
            else "the runtime profile has no flight-data folder"
        )
        self._current: tuple[str, str, int] | None = None  # (relative, profile, size)
        self._progress: float | None = None
        self._pending_count: int | None = None
        self._staged_count = 0
        self._last_staged: tuple[str, int, str] | None = None
        self._last_error: tuple[str, str] | None = None
        # When this runtime first connected to PX4 (UTC): later logs are its own.
        self._session_start: datetime | None = None
        self._known_armed: bool | None = None
        self._known_iii_stopped: bool | None = None
        self._last_change = 0.0
        self._drain: _Drain | None = None

    @property
    def enabled(self) -> bool:
        return self.profile is not None

    # -- state ---------------------------------------------------------------

    def state(self) -> Px4LogStagingState:
        with self._lock:
            current = self._current
            last = self._last_staged
            error = self._last_error
            return Px4LogStagingState(
                enabled=self.enabled,
                state=self._phase,
                detail=self._detail,
                directory=str(self.directory) if self.directory is not None else None,
                current_file=current[0] if current else None,
                current_profile=current[1] if current else None,
                current_size_bytes=current[2] if current else None,
                progress=self._progress if current else None,
                pending_count=self._pending_count,
                staged_count=self._staged_count,
                last_staged_file=last[0] if last else None,
                last_staged_size_bytes=last[1] if last else None,
                last_staged_at=last[2] if last else None,
                last_error=error[0] if error else None,
                last_error_at=error[1] if error else None,
            )

    def _set(self, phase: Phase, detail: str, *, current: tuple[str, str, int] | None = None) -> None:
        with self._lock:
            self._phase = phase
            self._detail = detail
            self._current = current
            self._progress = 0.0 if current else None

    def _fail(self, message: str) -> None:
        with self._lock:
            self._last_error = (message, self._now_iso())
        self._emit(message, "warning")

    def _emit(self, message: str, severity: str = "info") -> None:
        if self._event is None:
            return
        try:
            self._event(message, severity)
        except Exception:
            pass

    def _now_iso(self) -> str:
        return datetime.fromtimestamp(self._wall(), timezone.utc).isoformat().replace("+00:00", "Z")

    # -- the loop ------------------------------------------------------------

    async def run(
        self,
        system: Any,
        armed: Callable[[], bool | None],
        exclusive: asyncio.Lock | None = None,
    ) -> None:
        """Back-sync on entering disarmed-and-III-stopped; never returns."""
        if not self.enabled:
            await asyncio.Event().wait()
        exclusive = exclusive or asyncio.Lock()
        if self._session_start is None:
            self._session_start = datetime.fromtimestamp(self._wall(), timezone.utc)
        # A new connection is a new mavsdk_server: nothing is still being
        # sent into a partial file left from before.
        self._drain = None
        self._remove_partial_files()
        self._known_armed = None
        self._known_iii_stopped = None
        self._last_change = self._monotonic()
        self._set(
            "idle",
            "connected to PX4; stages PX4's logs while disarmed with III stopped",
        )
        # A pass is owed on connecting and whenever the gate closed.
        owed = True
        try:
            while True:
                self._drain_tick()
                closed = self._closed(armed)
                if closed is not None:
                    owed = True
                    self._show_closed(closed)
                elif owed:
                    if await self.back_sync(system, armed, exclusive) != "closed":
                        owed = False
                await asyncio.sleep(self._poll)
        finally:
            self._set("idle", "waiting for the PX4 link")

    def _closed(self, armed: Callable[[], bool | None]) -> _Closed | None:
        """Why no download may run now; None while disarmed with III stopped.

        A missing arm reading keeps the last known one (a telemetry gap does
        not end a download); III's state is read as it is.
        """
        now = self._monotonic()
        value = armed()
        if value is not None:
            if self._known_armed is not None and value != self._known_armed:
                self._last_change = now
            self._known_armed = value
        iii = self._iii_state() if self._iii_state is not None else "stopped"
        stopped = iii == "stopped"
        if self._known_iii_stopped is not None and stopped != self._known_iii_stopped:
            self._last_change = now
        self._known_iii_stopped = stopped
        if self._known_armed is True:
            return (
                "waiting_for_disarm",
                "armed: PX4 logs are staged once the aircraft is disarmed and III is stopped",
            )
        if self._known_armed is None:
            return ("waiting_for_disarm", "waiting for PX4's arm state")
        if iii in ("running", "transition"):
            return (
                "waiting_for_iii_stop",
                "disarmed; waiting for III to stop (PX4 logs are staged while III is stopped)",
            )
        if not stopped:
            return (
                "waiting_for_iii_stop",
                "disarmed; III's state is unknown, waiting for III to be stopped",
            )
        return None

    def _show_closed(self, closed: _Closed) -> None:
        # Keeps a more specific detail (a cancelled download) until the
        # reason changes.
        if self._phase != closed[0]:
            self._set(*closed)

    def iii_start_requested(self) -> str | None:
        """A III start is about to run: what it does to staging, if anything.

        The start is never held up: it closes the gate, so the stager cancels
        a running download at its next poll and PX4 finishes sending it in
        the background (MAVSDK cannot stop it).
        """
        with self._lock:
            phase = self._phase
            current = self._current
        drain = self._drain
        if phase == "downloading" and current is not None:
            message = (
                f"III start requested during the download of PX4 log {current[0]}: "
                "the download is cancelled and PX4 finishes sending it in the background; "
                "it is staged once III is stopped while disarmed"
            )
        elif drain is not None:
            message = (
                f"III start requested while PX4 still sends the cancelled log {drain.path.name}; "
                "III starts anyway"
            )
        else:
            return None
        self._emit(message)
        return message

    async def back_sync(
        self,
        system: Any,
        armed: Callable[[], bool | None],
        exclusive: asyncio.Lock,
    ) -> str:
        """Stage every closed, unstaged log, newest first; ``"closed"`` if interrupted."""
        assert self.profile is not None
        try:
            self._set("waiting_for_log_close", "disarmed: waiting for PX4 to close its log")
            await self._settle(armed)
            closed, listed = await self._closed_entries(system, armed, exclusive)
            staged = staged_index(self.root)
            missing = sorted(
                (entry for entry in closed if (entry.file_name, entry.size) not in staged),
                key=chronological,
                reverse=True,
            )
            with self._lock:
                self._pending_count = len(missing)
            next_start = _next_starts(listed)
            index: list[RosbagEvidenceIndex] = []

            def evidence() -> RosbagEvidenceIndex:
                if not index:
                    index.append(RosbagEvidenceIndex(self.root))
                return index[0]

            for entry in missing:
                await self._settle(armed)
                profile, reason = sort_log(
                    entry,
                    next_start=next_start(entry),
                    own_profile=self.profile,
                    session_start=self._session_start,
                    evidence=evidence,
                )
                path = self.root / profile / PX4_LOGS / entry.relative_path
                try:
                    # Held for this log only: the clock keeper runs between logs.
                    async with exclusive:
                        await self._download(system, armed, entry, closed[entry], path, profile, reason)
                except (_GateClosed, asyncio.CancelledError):
                    raise
                except Exception as exc:
                    self._fail(f"staging PX4 log {entry.relative_path.as_posix()} failed: {exc}")
                staged.add((entry.file_name, entry.size))
                with self._lock:
                    self._pending_count = max(0, (self._pending_count or 1) - 1)
            if missing:
                self._set("idle", f"PX4 log back sync done; {len(missing)} log(s) handled")
            else:
                self._set("idle", "every closed PX4 log is staged")
            return "idle"
        except _GateClosed:
            return "closed"
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self._fail(f"PX4 log staging failed: {exc}")
            self._set("idle", "staging failed; retried on the next pass")
            return "failed"

    async def _settle(self, armed: Callable[[], bool | None]) -> None:
        """Wait until settled and no cancelled transfer is running."""
        while True:
            self._drain_tick()
            closed = self._closed(armed)
            if closed is not None:
                self._set(*closed)
                raise _GateClosed()
            settled = self._monotonic() - self._last_change >= self._settle_seconds
            if settled and self._drain is None:
                return
            if self._drain is not None:
                if self._phase != "draining":
                    self._set(
                        "draining",
                        f"PX4 is still sending the cancelled log {self._drain.path.name} "
                        "(MAVSDK cannot stop a download); waiting for it to finish",
                    )
            elif self._phase != "waiting_for_log_close":
                self._set(
                    "waiting_for_log_close",
                    "disarmed with III stopped: waiting before the next download",
                )
            await asyncio.sleep(self._poll)

    async def _list(self, system: Any, exclusive: asyncio.Lock) -> dict[Px4LogEntry, Any]:
        async with exclusive:
            raw = await asyncio.wait_for(system.log_files.get_entries(), timeout=self._list_timeout)
        return {Px4LogEntry.from_mavsdk(entry): entry for entry in raw}

    async def _closed_entries(
        self, system: Any, armed: Callable[[], bool | None], exclusive: asyncio.Lock
    ) -> tuple[dict[Px4LogEntry, Any], list[Px4LogEntry]]:
        """PX4's logs whose name and size held still across two listings, and all."""
        previous = await self._list(system, exclusive)
        current = previous
        for check in range(self._stable_checks):
            await self._hold_open(armed, self._stable_seconds)
            current = await self._list(system, exclusive)
            if not current or max(current, key=chronological) in previous:
                break
            if check + 1 < self._stable_checks:
                # The newest log is still growing; look again.
                previous = current
        # A log open since PX4's boot keeps growing: only the closed ones.
        closed = {entry: raw for entry, raw in current.items() if entry in previous}
        return closed, list(current)

    async def _hold_open(self, armed: Callable[[], bool | None], seconds: float) -> None:
        deadline = self._monotonic() + seconds
        while self._monotonic() < deadline:
            closed = self._closed(armed)
            if closed is not None:
                self._set(*closed)
                raise _GateClosed()
            await asyncio.sleep(self._poll)

    async def _download(
        self,
        system: Any,
        armed: Callable[[], bool | None],
        entry: Px4LogEntry,
        raw: Any,
        path: Path,
        profile: str,
        reason: str,
    ) -> None:
        relative = entry.relative_path.as_posix()
        part = path.with_name(path.name + PART_SUFFIX)
        path.parent.mkdir(parents=True, exist_ok=True)
        with contextlib.suppress(FileNotFoundError):
            part.unlink()
        self._set(
            "downloading",
            f"downloading {relative} into {profile} ({reason})",
            current=(relative, profile, entry.size),
        )
        started = self._monotonic()
        timeout = DOWNLOAD_TIMEOUT_MARGIN_SECONDS + entry.size / MIN_DOWNLOAD_RATE_BPS
        task = asyncio.create_task(self._receive(system, raw, part))
        renamed = False
        abandoned = False
        try:
            while not task.done():
                closed = self._closed(armed)
                if closed is not None:
                    await self._abandon(task, part, entry, timeout)
                    abandoned = True
                    if closed[0] == "waiting_for_disarm":
                        message = (
                            f"the vehicle armed during the download of PX4 log {relative}: "
                            "cancelled; it is staged once disarmed with III stopped"
                        )
                    else:
                        message = (
                            f"III started during the download of PX4 log {relative}: "
                            "cancelled (PX4 finishes sending it in the background); "
                            "it is staged once III is stopped while disarmed"
                        )
                    self._set(closed[0], message)
                    self._emit(message)
                    raise _GateClosed()
                if self._monotonic() - started > timeout:
                    await self._abandon(task, part, entry, timeout)
                    abandoned = True
                    raise TimeoutError(f"the download of {relative} stalled")
                await asyncio.wait({task}, timeout=self._poll)
            task.result()
            size = part.stat().st_size
            if size != entry.size:
                raise RuntimeError(f"downloaded {size} bytes of {relative}, PX4 lists {entry.size}")
            os.replace(part, path)
            renamed = True
        finally:
            if not task.done():
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
            if not renamed and not abandoned:
                with contextlib.suppress(OSError):
                    part.unlink()
        elapsed = self._monotonic() - started
        with self._lock:
            self._last_staged = (str(path), entry.size, self._now_iso())
            self._staged_count += 1
        message = (
            f"PX4 log staged: {path} ({entry.size / 1e6:.1f} MB in {elapsed:.0f} s); "
            f"profile {profile}: {reason}"
        )
        self._set("idle", message)
        self._emit(message)

    async def _abandon(self, task: asyncio.Task, part: Path, entry: Px4LogEntry, timeout: float) -> None:
        """Stop following a download; MAVSDK keeps fetching it, so watch it end."""
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)
        watched = part.with_name(part.name + CANCELLED_SUFFIX)
        try:
            os.replace(part, watched)
        except FileNotFoundError:
            watched = part
        except OSError:
            watched = part
        try:
            size = watched.stat().st_size
        except OSError:
            size = 0
        now = self._monotonic()
        self._drain = _Drain(watched, entry.size, size, now, now + timeout)

    def _drain_tick(self) -> None:
        drain = self._drain
        if drain is None:
            return
        try:
            size = drain.path.stat().st_size
        except OSError:
            size = 0
        now = self._monotonic()
        if size != drain.size:
            drain.size = size
            drain.last_growth = now
        quiet = now - drain.last_growth
        if (
            (size >= drain.expected_size and quiet >= self._drain_quiet)
            or quiet >= self._drain_stall
            or now >= drain.deadline
        ):
            with contextlib.suppress(OSError):
                drain.path.unlink()
            self._drain = None

    def _remove_partial_files(self) -> None:
        for profile in _subdirectories(self.root):
            for path in (profile / PX4_LOGS).rglob("*.ulg" + PART_SUFFIX + "*"):
                with contextlib.suppress(OSError):
                    path.unlink()

    async def _receive(self, system: Any, raw: Any, part: Path) -> None:
        async for progress in system.log_files.download_log_file(raw, str(part)):
            value = getattr(progress, "progress", None)
            if isinstance(value, (int, float)):
                with self._lock:
                    self._progress = max(0.0, min(1.0, float(value)))

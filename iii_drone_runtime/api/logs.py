"""Runtime API log source model.

III's logs are kept per flight in the flight data tree (the system daemon
switches them at each cut)::

    /home/iii/ws/flight-data/<profile>/<UTC date>/<flight id>/logs/
        <node>/output.log           each III node's output during the flight
        journal/runtime_api.log, journal/system_daemon.log

The runtime's log sources are the open flight's: the one the daemon reports,
else the newest flight folder of the profile.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
import os
from pathlib import Path
import re
from typing import AsyncIterator, Callable

# The flight's UTC start; ``_2`` and up when two started in one second.
SESSION_ID = re.compile(r"^\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}Z(_\d+)?$")
_DATE = re.compile(r"^\d{4}-\d{2}-\d{2}$")
LOGS = "logs"
JOURNAL = "journal"
# Not entities: the journal, and the ground computer's own logs.
_NOT_ENTITIES = {JOURNAL, "ground"}
# A node's captured output in the flight; older trees used current.log.
_ENTITY_LOG_FILES = ("output.log", "current.log", "process.log")


@dataclass(frozen=True)
class LogSource:
    source_id: str
    label: str
    kind: str
    path: Path | None = None

    def as_dict(self) -> dict:
        return {
            "source_id": self.source_id,
            "label": self.label,
            "kind": self.kind,
            "path": str(self.path) if self.path else None,
        }


@dataclass(frozen=True)
class LogSession:
    """The logs folder of a flight (``session_id`` is the flight id)."""

    session_id: str
    directory: Path

    def as_dict(self) -> dict:
        return {"session_id": self.session_id, "directory": str(self.directory)}


def newest_log_session(profile_root: Path | None) -> LogSession | None:
    """The newest flight's ``logs/`` under ``<profile_root>/<UTC date>/<flight id>/``."""
    if profile_root is None:
        return None
    try:
        dates = [path for path in profile_root.iterdir() if path.is_dir() and _DATE.match(path.name)]
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return None
    for date in sorted(dates, key=lambda path: path.name, reverse=True):
        try:
            flights = [path for path in date.iterdir() if path.is_dir() and SESSION_ID.match(path.name)]
        except OSError:
            continue
        if flights:
            newest = max(flights, key=lambda path: _session_order(path.name))
            return LogSession(newest.name, newest / LOGS)
    return None


def _session_order(session_id: str) -> tuple[str, int]:
    stamp, _, clash = session_id.partition("Z")
    clash = clash.lstrip("_")
    return (stamp, int(clash) if clash.isdigit() else 1)


def resolve_log_session(
    *,
    session_id: str | None,
    session_dir: str | os.PathLike[str] | None,
    profile_root: Path | None,
) -> LogSession | None:
    """The daemon's open flight's logs when readable, else the newest flight's."""
    if session_dir:
        directory = Path(session_dir)
        if directory.is_dir():
            return LogSession(session_id or directory.parent.name, directory)
    return newest_log_session(profile_root)


def session_log_sources(session: LogSession) -> list[LogSource]:
    """The runtime API's and daemon's journals and every node's output."""
    root = session.directory
    sources = [
        LogSource("runtime_api", "III runtime API", "file", root / JOURNAL / "runtime_api.log"),
        LogSource("daemon", "III system daemon", "file", root / JOURNAL / "system_daemon.log"),
    ]
    try:
        entities = sorted(
            path
            for path in root.iterdir()
            if path.is_dir() and not path.is_symlink() and path.name not in _NOT_ENTITIES
        )
    except OSError:
        entities = []
    for entity in entities:
        path = next(
            (entity / name for name in _ENTITY_LOG_FILES if (entity / name).is_file()),
            entity / _ENTITY_LOG_FILES[0],
        )
        sources.append(LogSource(entity.name, entity.name, "entity", path))
    return sources


class LogSourceProvider:
    """Fixed sources, or those of the active log session (``session``)."""

    def __init__(
        self,
        sources: list[LogSource] | None = None,
        *,
        session: Callable[[], LogSession | None] | None = None,
    ):
        self._fixed = sources
        self._session = session

    @property
    def _sources(self) -> list[LogSource]:
        if self._fixed is not None:
            return self._fixed
        session = self.session()
        if session is None:
            # No flight yet: the journals are listed without a file.
            return [
                LogSource("runtime_api", "III runtime API", "file"),
                LogSource("daemon", "III system daemon", "file"),
            ]
        return session_log_sources(session)

    def session(self) -> LogSession | None:
        if self._session is None:
            return None
        try:
            return self._session()
        except Exception:  # silent: a status read never fails; the fallback stands in
            return None

    def list_sources(self) -> list[LogSource]:
        sources = self._sources
        ids = {source.source_id for source in sources}
        if "all" not in ids:
            return [*sources, LogSource("all", "All logs", "aggregate")]
        return list(sources)

    def tail(self, source_id: str, *, lines: int = 200) -> list[dict]:
        source = self._get(source_id)
        if source.source_id == "all":
            rows = []
            for item in self.list_sources():
                if item.source_id == "all":
                    continue
                rows.extend(self.tail(item.source_id, lines=lines))
            return rows[-lines:]
        if source.path is None:
            return [
                self._line_row(
                    source,
                    f"{source.label} has no readable file-backed log configured for this runtime profile.",
                )
            ]
        if not source.path.is_file():
            return [self._line_row(source, f"{source.path} is not readable.")]
        return [self._line_row(source, line) for line in _tail_lines(source.path, lines)]

    def download(self, source_id: str) -> str:
        lines = self.tail(source_id, lines=10_000)
        return "\n".join(f"[{line['source_id']}] {line['line']}" for line in lines)

    def tail_directory(
        self, source_id: str, directory: Path, *, lines: int = 200
    ) -> list[dict]:
        """Tail a daemon-authenticated entity directory not in the static list."""

        if directory.is_symlink() or not directory.is_dir():
            return [
                self._line_row(
                    LogSource(source_id, source_id, "entity"),
                    f"{directory} is not a readable log directory.",
                )
            ]
        current = next(
            (directory / name for name in _ENTITY_LOG_FILES if (directory / name).is_file()),
            None,
        )
        candidates = [path for path in directory.rglob("*.log") if path.is_file()]
        selected = current if current is not None else (
            max(candidates, key=lambda path: path.stat().st_mtime)
            if candidates
            else None
        )
        source = LogSource(source_id, source_id, "entity", selected)
        if selected is None:
            return [
                self._line_row(
                    source, f"{directory} contains no readable log file."
                )
            ]
        return self.tail_source(source, lines=lines)

    def tail_source(self, source: LogSource, *, lines: int = 200) -> list[dict]:
        if source.path is None or not source.path.is_file():
            return [self._line_row(source, f"{source.path} is not readable.")]
        return [self._line_row(source, line) for line in _tail_lines(source.path, lines)]

    async def follow(
        self,
        source_id: str,
        *,
        initial_lines: int = 200,
        poll_interval_seconds: float = 0.1,
        max_batch_lines: int = 100,
    ) -> AsyncIterator[dict]:
        sources = self._follow_sources(source_id)
        # Each poll reads only what was appended: re-reading whole files made
        # a follower's CPU grow with the size of the logs it followed.
        followed: list[tuple[LogSource, _AppendedLineReader, list[str]]] = []
        for source in sources:
            if source.path is None or not source.path.exists():
                for line in self._read_lines(source)[-initial_lines:]:
                    yield self._line_row(source, line)
            if source.path is None:
                continue
            reader = _AppendedLineReader(source.path)
            for line in reader.read_new()[-initial_lines:]:
                yield self._line_row(source, line)
            followed.append((source, reader, []))

        while True:
            emitted = False
            for source, reader, backlog in followed:
                backlog.extend(reader.read_new())
                batch = backlog[:max_batch_lines]
                del backlog[:max_batch_lines]
                for line in batch:
                    emitted = True
                    yield self._line_row(source, line)
            if not emitted:
                await asyncio.sleep(poll_interval_seconds)

    def _get(self, source_id: str) -> LogSource:
        for source in self.list_sources():
            if source.source_id == source_id:
                return source
        raise KeyError(f"unknown log source: {source_id}")

    def _follow_sources(self, source_id: str) -> list[LogSource]:
        source = self._get(source_id)
        if source.source_id == "all":
            return [item for item in self.list_sources() if item.source_id != "all"]
        return [source]

    def _read_lines(self, source: LogSource) -> list[str]:
        if source.path is None:
            return [f"{source.label} has no readable file-backed log configured for this runtime profile."]
        if not source.path.exists():
            return [f"{source.path} is not readable."]
        return source.path.read_text(encoding="utf-8").splitlines()

    def _line_row(self, source: LogSource, line: str) -> dict:
        return {
            "source_id": source.source_id,
            "source_label": source.label,
            "kind": source.kind,
            "line": line,
        }


class _AppendedLineReader:
    """Complete lines appended to a log file since the previous read."""

    def __init__(self, path: Path):
        self._path = path
        self._inode: int | None = None
        self._offset = 0
        self._partial = b""

    def read_new(self) -> list[str]:
        try:
            status = self._path.stat()
            if status.st_ino != self._inode or status.st_size < self._offset:
                # Replaced or truncated: start over.
                self._inode = status.st_ino
                self._offset = 0
                self._partial = b""
            if status.st_size == self._offset:
                return []
            with self._path.open("rb") as handle:
                handle.seek(self._offset)
                data = handle.read(status.st_size - self._offset)
        except OSError:  # silent: absent or unreadable; the fallback stands in
            return []
        self._offset += len(data)
        chunks = (self._partial + data).split(b"\n")
        # A line still being written stays pending until its newline arrives.
        self._partial = chunks.pop()
        return [chunk.rstrip(b"\r").decode("utf-8", errors="replace") for chunk in chunks]


def _tail_lines(path: Path, count: int, block_bytes: int = 65536) -> list[str]:
    """The last count lines, read backwards from the end of the file."""
    with path.open("rb") as handle:
        position = handle.seek(0, os.SEEK_END)
        data = b""
        while position > 0 and data.count(b"\n") <= count:
            step = min(block_bytes, position)
            position -= step
            handle.seek(position)
            data = handle.read(step) + data
    lines = data.splitlines()
    if position > 0:
        lines = lines[1:]  # starts mid-line
    return [line.decode("utf-8", errors="replace") for line in lines[-count:]] if count > 0 else []

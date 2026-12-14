"""Simple, immediate runtime event logging for developer-operated aircraft."""

from __future__ import annotations

from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import time
from typing import Any, Mapping
from uuid import uuid4


def _record(event: Any) -> dict[str, Any]:
    if hasattr(event, "model_dump"):
        value = event.model_dump(mode="json")
    elif isinstance(event, Mapping):
        value = dict(event)
    else:
        raise TypeError("runtime log event is not contract serializable")
    if not isinstance(value, dict):
        raise TypeError("runtime log event must serialize to an object")
    return value


# Rotation: each session file holds at most MAX_FILE_BYTES (the older half is
# moved to ``<name>.1.jsonl``, replacing the previous one); at each start only
# the newest KEEP_SESSIONS sessions within KEEP_BYTES are kept. The system
# daemon copies the newest session's events into each flight record
# (docs/flight-data.md "Operator commands"), so nothing a flight needs lives
# only here.
MAX_FILE_BYTES = 20_000_000
KEEP_SESSIONS = 50
KEEP_BYTES = 200_000_000
# Beside each session's events: the boot and process that wrote them. The
# daemon copies only this boot's sessions into the open flight, in their start
# order on the boot's monotonic clock (docs/flight-data.md "Operator commands").
SESSION_FILE = "session.json"
BOOT_ID_PATH = Path("/proc/sys/kernel/random/boot_id")


def read_boot_id(path: Path = BOOT_ID_PATH) -> str:
    try:
        return path.read_text(encoding="ascii").strip()
    except OSError:  # silent: absent or unreadable; the session names no boot
        return ""


def write_session_file(session_root: Path, session_id: str, *, boot_id: str | None = None,
                       pid: int | None = None, monotonic_ns: int | None = None) -> Path:
    """``session.json``: ``session_id``, ``boot_id``, ``pid``, ``monotonic_ns``, ``started_at`` (fsynced)."""
    document = {
        "session_id": session_id,
        "boot_id": read_boot_id() if boot_id is None else boot_id,
        "pid": os.getpid() if pid is None else pid,
        "monotonic_ns": time.monotonic_ns() if monotonic_ns is None else monotonic_ns,
        "started_at": datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z"),
    }
    path = session_root / SESSION_FILE
    staging = session_root / f".{SESSION_FILE}.tmp"
    with staging.open("w", encoding="utf-8") as stream:
        stream.write(json.dumps(document, sort_keys=True) + "\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(staging, path)
    return path


def prune_sessions(sessions: Path, *, keep: int = KEEP_SESSIONS, keep_bytes: int = KEEP_BYTES) -> list[str]:
    """Delete the oldest session directories beyond ``keep`` or ``keep_bytes``."""
    try:
        entries = [entry for entry in sessions.iterdir() if entry.is_dir() and not entry.is_symlink()]
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return []

    def modified(entry: Path) -> float:
        try:
            return entry.stat().st_mtime
        except OSError:  # silent: absent or unreadable; the fallback stands in
            return 0.0

    def size(entry: Path) -> int:
        total = 0
        for item in entry.iterdir():
            try:
                total += item.stat().st_size
            except OSError:
                continue
        return total

    removed = []
    total = 0
    for index, entry in enumerate(sorted(entries, key=modified, reverse=True)):
        total += size(entry)
        if index < keep and total <= keep_bytes:
            continue
        for item in entry.iterdir():
            try:
                item.unlink()
            except OSError:  # silent: teardown or cleanup, best effort
                pass
        try:
            entry.rmdir()
            removed.append(entry.name)
        except OSError:  # silent: teardown or cleanup, best effort
            pass
    return removed


class RuntimeSessionLogs:
    """Append runtime events immediately to a normal writable session directory.

    The prototype Pi has no release receiver or clock authority. Event logging
    must therefore never wait for a signed clock state or durable flush token.
    Bounded: see ``MAX_FILE_BYTES`` and ``prune_sessions``.
    """

    def __init__(self, root: Path, *, debug_enabled: bool = False, max_file_bytes: int = MAX_FILE_BYTES) -> None:
        self.root = root
        self.debug_enabled = debug_enabled
        self.max_file_bytes = max_file_bytes
        self.session_id = f"runtime-{uuid4().hex[:24]}"
        self.session_root = root / "sessions" / self.session_id
        self.session_root.mkdir(parents=True, exist_ok=True)
        try:
            write_session_file(self.session_root, self.session_id)
        except OSError:  # silent: without it the daemon copies nothing of this session
            pass
        prune_sessions(root / "sessions", keep=KEEP_SESSIONS)
        self._closed = False

    def append(self, event: Any) -> None:
        if self._closed:
            raise RuntimeError("runtime session log is already closed")
        self._append(
            "runtime-api",
            {"monotonic_ns": time.monotonic_ns(), "event": _record(event)},
        )

    def append_debug(
        self, *, source: str, message: str, details: Mapping[str, Any] | None = None
    ) -> None:
        if self._closed:
            raise RuntimeError("runtime session log is already closed")
        if not self.debug_enabled:
            raise RuntimeError("runtime session debug mode is not enabled")
        if not re.fullmatch(r"[a-z][a-z0-9_.-]{0,63}", source):
            raise ValueError("runtime debug source is invalid")
        self._append(
            f"debug-{source}",
            {
                "monotonic_ns": time.monotonic_ns(),
                "message": message,
                "details": dict(details or {}),
                "session_scoped_debug": True,
            },
        )

    def _append(self, source: str, record: Mapping[str, Any]) -> None:
        path = self.session_root / f"{source}.jsonl"
        try:
            if path.stat().st_size >= self.max_file_bytes:
                path.replace(self.session_root / f"{source}.1.jsonl")
        except OSError:  # silent: absent or unreadable; the fallback stands in
            pass
        with path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, sort_keys=True, separators=(",", ":")) + "\n")

    def close(self) -> None:
        self._closed = True

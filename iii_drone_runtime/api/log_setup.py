"""Logging of the Runtime API process: one configured handler, real journal
priorities, and a request log without the heartbeat access lines.

Under systemd (``JOURNAL_STREAM`` set) every line starts with the syslog
priority (``<3>`` ERROR, ``<4>`` WARNING, ``<6>`` INFO, ``<7>`` DEBUG), which
journald parses by default (``SyslogLevelPrefix=yes``), so ``journalctl -p
warning`` finds the warnings; the journal adds the time. Elsewhere (a terminal,
a file) the line carries the time instead.
"""

from __future__ import annotations

import logging
import os
import sys
import time
from typing import Any, TextIO

_SYSLOG_PRIORITY = {
    logging.CRITICAL: 2,
    logging.ERROR: 3,
    logging.WARNING: 4,
    logging.INFO: 6,
    logging.DEBUG: 7,
}

# Paths whose successful requests are not logged (polled every few seconds).
QUIET_PATHS = frozenset({"/session/heartbeat"})
# A failing GET or quiet request is logged at most once per key in this window.
REPEAT_WINDOW_S = 30.0


def syslog_priority(levelno: int) -> int:
    for level in (logging.CRITICAL, logging.ERROR, logging.WARNING, logging.INFO):
        if levelno >= level:
            return _SYSLOG_PRIORITY[level]
    return _SYSLOG_PRIORITY[logging.DEBUG]


class JournalFormatter(logging.Formatter):
    """``<P>LEVEL [logger] message`` for journald, ``time LEVEL [logger] message`` otherwise."""

    def __init__(self, *, journal: bool):
        fmt = "%(levelname)s [%(name)s] %(message)s"
        super().__init__(fmt if journal else "%(asctime)s " + fmt)
        self.journal = journal

    def format(self, record: logging.LogRecord) -> str:
        text = super().format(record)
        if not self.journal:
            return text
        prefix = f"<{syslog_priority(record.levelno)}>"
        # journald reads the prefix per line: carry it onto traceback lines.
        return "\n".join(prefix + line for line in text.split("\n"))


def configure_logging(level: int = logging.INFO, stream: TextIO | None = None) -> logging.Handler:
    """Give the root logger one handler at ``level`` (replacing any earlier one of ours)."""
    journal = bool(os.environ.get("JOURNAL_STREAM"))
    handler = logging.StreamHandler(stream if stream is not None else sys.stdout)
    handler.setFormatter(JournalFormatter(journal=journal))
    handler._iii_runtime_handler = True  # type: ignore[attr-defined]
    root = logging.getLogger()
    for existing in list(root.handlers):
        if getattr(existing, "_iii_runtime_handler", False):
            root.removeHandler(existing)
    root.addHandler(handler)
    root.setLevel(level)
    return handler


REQUEST_LOGGER = logging.getLogger("iii_drone_runtime.requests")


class RequestLog:
    """One line per state-changing request; failures at WARNING, repeats bounded."""

    def __init__(self, *, clock: Any = time.monotonic, logger: logging.Logger = REQUEST_LOGGER):
        self._clock = clock
        self._logger = logger
        self._last: dict[tuple[str, str, int], float] = {}

    def observe(self, method: str, path: str, status: int, duration_ms: float, client: str) -> None:
        quiet = method == "GET" or path in QUIET_PATHS
        if quiet and status < 400:
            return
        if quiet:
            key = (method, path, status)
            now = self._clock()
            last = self._last.get(key)
            if last is not None and now - last < REPEAT_WINDOW_S:
                return
            self._last[key] = now
        self._logger.log(
            logging.WARNING if status >= 400 else logging.INFO,
            "%s %s %d %.0f ms from %s",
            method,
            path,
            status,
            duration_ms,
            client,
        )


def install_request_logging(app: Any, request_log: RequestLog | None = None) -> RequestLog:
    """Log requests through ``RequestLog`` (replaces uvicorn's access log)."""
    log = request_log or RequestLog()

    @app.middleware("http")
    async def _log_request(request: Any, call_next: Any) -> Any:
        started = time.monotonic()
        status = 500
        try:
            response = await call_next(request)
            status = response.status_code
            return response
        finally:
            client = request.client.host if request.client is not None else "-"
            log.observe(
                request.method,
                request.url.path,
                status,
                (time.monotonic() - started) * 1000.0,
                client,
            )

    return log

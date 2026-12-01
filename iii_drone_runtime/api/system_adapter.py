"""Systemd and daemon-socket adapter for iii-runtime-api."""

from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
from threading import Lock
from time import monotonic
from typing import Callable, Protocol

from iii_drone_runtime.daemon.client import DaemonClient

from .iii_lifecycle import classify_iii


class SystemdRunner(Protocol):
    def is_active(self, service: str) -> bool: ...

    def start(self, service: str) -> None: ...

    def restart(self, service: str) -> None: ...


IS_ACTIVE_CACHE_SECONDS = 1.0


class SubprocessSystemdRunner:
    """systemctl calls; is-active results are reused briefly.

    Mission and system state read the daemon's unit state several times per
    vehicle-control refresh; a systemctl process per read was a measurable
    part of the runtime API's CPU on the Pi.
    """

    def __init__(self, clock: Callable[[], float] = monotonic):
        self._clock = clock
        self._lock = Lock()
        self._active: dict[str, tuple[float, bool]] = {}

    def is_active(self, service: str) -> bool:
        import subprocess

        with self._lock:
            cached = self._active.get(service)
            if cached is not None and self._clock() - cached[0] < IS_ACTIVE_CACHE_SECONDS:
                return cached[1]
        active = subprocess.run(["systemctl", "is-active", "--quiet", service], check=False).returncode == 0
        with self._lock:
            self._active[service] = (self._clock(), active)
        return active

    def start(self, service: str) -> None:
        import subprocess

        self._forget(service)
        try:
            subprocess.run(DaemonClient._systemctl_command("start", service), check=True)
        finally:
            self._forget(service)

    def restart(self, service: str) -> None:
        import subprocess

        self._forget(service)
        try:
            subprocess.run(DaemonClient._systemctl_command("restart", service), check=True)
        finally:
            self._forget(service)

    def _forget(self, service: str) -> None:
        with self._lock:
            self._active.pop(service, None)


@dataclass(frozen=True)
class RuntimeSystemStatus:
    api_state: str
    daemon_systemd_state: str
    daemon_socket_state: str
    runtime_booted: bool | None
    system_active: bool | None
    error: str | None = None
    # running | stopped | transition | unknown (see iii_lifecycle.classify_iii)
    iii_state: str = "unknown"
    # The daemon's active log session (Supervision's system status), if any.
    log_session_id: str | None = None
    log_session_dir: str | None = None

    def as_dict(self) -> dict:
        return {
            "api_state": self.api_state,
            "daemon_systemd_state": self.daemon_systemd_state,
            "daemon_socket_state": self.daemon_socket_state,
            "runtime_booted": self.runtime_booted,
            "system_active": self.system_active,
            "error": self.error,
            "iii_state": self.iii_state,
            "log_session_id": self.log_session_id,
            "log_session_dir": self.log_session_dir,
        }


def daemon_log_session(daemon_status: dict | None) -> tuple[str | None, str | None]:
    """The (session id, session folder) the daemon reports, if it reports one.

    Supervision keeps III's logs per session under
    ``flight-data/<profile>/logs/<UTC date>/<session id>/``; it reports the
    active one either flat (``session_id``/``session_dir``, ``log_session_*``)
    or as a ``session`` (``log_session``) mapping.
    """
    if not isinstance(daemon_status, dict):
        return None, None
    session_id = daemon_status.get("log_session_id") or daemon_status.get("session_id")
    session_dir = daemon_status.get("log_session_dir") or daemon_status.get("session_dir")
    nested = daemon_status.get("log_session") or daemon_status.get("session")
    if isinstance(nested, dict):
        session_id = session_id or nested.get("session_id") or nested.get("id")
        session_dir = (
            session_dir
            or nested.get("session_dir")
            or nested.get("dir")
            or nested.get("directory")
            or nested.get("path")
        )
    return (
        str(session_id) if session_id else None,
        str(session_dir) if session_dir else None,
    )


class RuntimeSystemAdapter:
    def __init__(
        self,
        *,
        daemon_client: DaemonClient | None = None,
        systemd: SystemdRunner | None = None,
        daemon_service: str = "iii-system-daemon.service",
    ):
        self.daemon_client = daemon_client or DaemonClient()
        self.systemd = systemd or SubprocessSystemdRunner()
        self.daemon_service = daemon_service

    def status(self) -> RuntimeSystemStatus:
        daemon_active = self.systemd.is_active(self.daemon_service)
        daemon_socket_up = False
        daemon_status: dict | None = None
        error: str | None = None
        try:
            runtime_status = getattr(self.daemon_client, "runtime_status", None)
            if callable(runtime_status):
                daemon_status = runtime_status()
                daemon_socket_up = True
            elif self.daemon_client.ping():
                daemon_status = self.daemon_client.status()
                daemon_socket_up = True
        except Exception as exc:  # pragma: no cover - defensive runtime path
            error = str(exc)

        managed_nodes = (daemon_status or {}).get("managed_nodes") or {}
        system_active = (daemon_status or {}).get("active")
        if system_active is None and managed_nodes:
            system_active = all(label == "active" for label in managed_nodes.values())

        session_id, session_dir = daemon_log_session(daemon_status)
        return RuntimeSystemStatus(
            api_state="up",
            daemon_systemd_state="active" if daemon_active else "inactive",
            daemon_socket_state="responding" if daemon_socket_up else "unavailable",
            runtime_booted=daemon_status.get("booted") if daemon_status is not None else None,
            system_active=system_active,
            error=error,
            iii_state=classify_iii(
                daemon_status if daemon_socket_up else None,
                daemon_unit_active=daemon_active,
            ),
            log_session_id=session_id,
            log_session_dir=session_dir,
        )

    def start_daemon(self) -> RuntimeSystemStatus:
        self.systemd.start(self.daemon_service)
        return self.status()

    def restart_daemon(self) -> RuntimeSystemStatus:
        self.systemd.restart(self.daemon_service)
        return self.status()

    def list_nodes(self) -> list[str]:
        return self.daemon_client.list_nodes()

    def list_services(self) -> list[str]:
        return self.daemon_client.list_services()

    def log_dir(self, entity_id: str, *, session_dir: str | os.PathLike[str] | None = None) -> str:
        """An entity's log folder in the active log session.

        ``<session_dir>/<entity_id>`` when the session holds it, else the
        folder the daemon reports.
        """
        if session_dir is not None and entity_id and "/" not in entity_id and entity_id not in {".", ".."}:
            candidate = Path(session_dir) / entity_id
            if candidate.is_dir() and not candidate.is_symlink():
                return str(candidate)
        return self.daemon_client.log_dir(entity_id)

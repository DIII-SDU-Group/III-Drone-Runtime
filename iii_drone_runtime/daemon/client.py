"""Socket client for the III system-manager daemon."""

from __future__ import annotations

import json
import os
from pathlib import Path
import socket
import subprocess
import time


class DaemonCommandRefused(RuntimeError):
    """The daemon refused a command with a code, e.g. while the newest PX4 log
    downloads (``PX4_LOG_DOWNLOAD_IN_PROGRESS``, with ``px4_log``)."""

    def __init__(self, message: str, *, code: str, response: dict):
        super().__init__(message)
        self.code = code
        self.response = response

    @property
    def px4_log(self) -> dict | None:
        value = self.response.get("px4_log")
        return value if isinstance(value, dict) else None

    @property
    def overridable(self) -> bool | None:
        """For an in-flight refusal: whether ``force`` would override it (a state PX4 has not reported)."""
        value = self.response.get("overridable")
        return value if isinstance(value, bool) else None

    def details(self) -> dict:
        details = {"daemon_code": self.code}
        if self.px4_log is not None:
            details["px4_log"] = self.px4_log
        refusals = self.response.get("refusals")
        if isinstance(refusals, list):
            details["refusals"] = refusals
        if self.overridable is not None:
            details["overridable"] = self.overridable
        return details


# A lifecycle request's progress fields (``lifecycle_progress`` in the daemon):
# the client's own operation id, so it can follow the operation before the
# daemon dequeues it, a title, who asked, and ``hold_open`` for an operation
# whose client adds its own steps afterwards.
# ``requester``: who asked (docs/flight-data.md "Requests"), which the daemon
# logs and writes into the open flight.
PROGRESS_FIELDS = ("operation_id", "title", "source", "hold_open", "requester")
# Lifecycle commands: answered when the operation ends, however long it takes
# while it makes progress. ``request_timeout_sec`` bounds a stall (no progress
# event of the daemon for that long), not the operation (a 254 s boot was
# reported failed at 240 s although it succeeded).
LIFECYCLE_COMMANDS = (
    "boot", "start", "stop", "restart", "shutdown", "service_start", "service_stop", "service_restart",
)
PROGRESS_PROBE_TIMEOUT_S = 10.0
# Requests that change the system or the vehicle: each carries its requester
# (``iii_drone_contracts.requester``) unless the caller names one. An older
# daemon ignores the key.
STATE_CHANGING_COMMANDS = LIFECYCLE_COMMANDS + (
    "px4_reboot", "flight_data_px4_download", "flight_data_cut", "autoboot", "kill_session", "lifecycle_check",
    "viz_start", "viz_stop", "record_request",
)


def process_requester(kind: str | None = None, **fields) -> dict | None:
    """This process as a requester (None when the requester module is not found)."""
    from . import requester as requester_module

    module = requester_module.load()
    if module is None:
        return None
    try:
        return module.for_process(kind, **fields)
    except Exception:  # noqa: BLE001  # silent: attribution never fails a request
        return None


def _progress_fields(progress: dict) -> dict:
    return {key: value for key, value in progress.items() if key in PROGRESS_FIELDS and value not in (None, False, "")}


class DaemonClient:
    """Client for the local daemon Unix-socket protocol.

    The daemon remains owned by `III-Drone-Supervision`; this runtime package
    owns the reusable transport/client surface used by `iii-runtime-api` and by
    the local CLI compatibility wrapper.
    """

    def __init__(self, requester: dict | None = None, requester_provider=None):
        # Who this client asks for (default: this process, its kind from its
        # command line and environment); a request may name its own, and
        # ``requester_provider`` (the Runtime API: the HTTP request being
        # served) names it per request when it returns one.
        self._requester = requester
        self._requester_resolved = requester is not None
        self.requester_provider = requester_provider
        runtime_dir = Path(os.environ.get("III_SYSTEM_RUNTIME_DIR", Path.cwd() / "runtime")).expanduser()
        runtime_dir.mkdir(parents=True, exist_ok=True)

        self.socket_path = Path(
            os.environ.get("III_SYSTEM_DAEMON_SOCKET", runtime_dir / "system_manager.sock")
        ).expanduser()
        self.daemon_log = Path(
            os.environ.get("III_SYSTEM_DAEMON_LOG", runtime_dir / "system_manager.log")
        ).expanduser()
        self.systemd_service = os.environ.get("III_SYSTEMD_DAEMON_SERVICE", "iii-system-daemon.service")
        self.request_timeout_sec = float(os.environ.get("III_SYSTEM_DAEMON_CLIENT_TIMEOUT_SEC", "240"))

    @property
    def requester(self) -> dict | None:
        if not getattr(self, "_requester_resolved", False):
            self._requester = process_requester()
            self._requester_resolved = True
        return self._requester

    @requester.setter
    def requester(self, value: dict | None) -> None:
        self._requester, self._requester_resolved = value, True

    def _provided_requester(self) -> dict | None:
        provider = getattr(self, "requester_provider", None)
        if provider is None:
            return None
        try:
            return provider()
        except Exception:  # noqa: BLE001  # silent: attribution never fails a request
            return None

    @staticmethod
    def _systemctl_command(*args: str) -> list[str]:
        command = ["systemctl", *args]
        if os.geteuid() != 0:
            command = ["sudo", "-n", *command]
        return command

    @staticmethod
    def _assert_systemd_available() -> None:
        result = subprocess.run(
            ["systemctl", "is-system-running"],
            check=False,
            capture_output=True,
            text=True,
        )
        output = f"{result.stdout}\n{result.stderr}".lower()
        unavailable_markers = (
            "offline",
            "not been booted with systemd",
            "failed to connect to bus",
            "host is down",
        )
        if any(marker in output for marker in unavailable_markers):
            raise RuntimeError(
                "System daemon must be managed by systemd, but systemd is not available. "
                "Rebuild/restart the devcontainer with systemd enabled."
            )

    def _systemd_service_is_active(self) -> bool:
        result = subprocess.run(
            ["systemctl", "is-active", "--quiet", self.systemd_service],
            check=False,
        )
        return result.returncode == 0

    def _progress_seq(self) -> int | None:
        """The daemon's progress event number (None when it cannot tell)."""
        try:
            result = self._request({"command": "lifecycle_progress", "since": 0, "wait_sec": 0.0},
                                   timeout_sec=PROGRESS_PROBE_TIMEOUT_S)
        except Exception:  # noqa: BLE001  # silent: a probe that fails counts as no progress
            return None
        seq = result.get("seq") if isinstance(result, dict) else None
        return seq if isinstance(seq, int) else None

    def _request(self, payload: dict, timeout_sec: float | None = None) -> dict:
        timeout = self.request_timeout_sec if timeout_sec is None else timeout_sec
        payload = dict(payload)
        daemon_timeout = float(os.environ.get("III_SYSTEM_DAEMON_REQUEST_TIMEOUT_SEC", str(timeout)))
        payload.setdefault("daemon_timeout_sec", max(timeout, daemon_timeout))
        if payload.get("command") in STATE_CHANGING_COMMANDS and not payload.get("requester"):
            requester = self._provided_requester() or self.requester
            if requester:
                payload["requester"] = requester
        follow = payload.get("command") in LIFECYCLE_COMMANDS
        last_seq = self._progress_seq() if follow else None
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.settimeout(timeout)
            client.connect(str(self.socket_path))
            client.sendall((json.dumps(payload) + "\n").encode("utf-8"))
            data = b""
            while not data.endswith(b"\n"):
                try:
                    chunk = client.recv(4096)
                except socket.timeout as exc:
                    if follow:
                        # Still running? Keep waiting while the operation moves.
                        seq = self._progress_seq()
                        if seq is not None and seq != last_seq:
                            last_seq = seq
                            continue
                        raise RuntimeError(
                            f"System daemon command '{payload.get('command')}' made no progress for {timeout:.1f}s"
                        ) from exc
                    raise RuntimeError(
                        f"Timed out waiting for system daemon response to '{payload.get('command')}' after {timeout:.1f}s"
                    ) from exc
                if not chunk:
                    break
                data += chunk
        if not data:
            raise RuntimeError("No response from system daemon.")
        response = json.loads(data.decode("utf-8"))
        if not response.get("ok"):
            message = response.get("error", "Unknown daemon error")
            code = response.get("code")
            if code:
                raise DaemonCommandRefused(str(message), code=str(code), response=response)
            raise RuntimeError(message)
        return response["result"]

    def ping(self) -> bool:
        if not self.socket_path.exists():
            return False
        try:
            self._request({"command": "ping"}, timeout_sec=2.0)
        except Exception:  # silent: a status read never fails; the fallback stands in
            return False
        return True

    def ensure_running(self, timeout_seconds: float = 10.0) -> None:
        self._assert_systemd_available()

        if self.ping():
            if not self._systemd_service_is_active():
                raise RuntimeError(
                    f"System daemon socket is responding, but {self.systemd_service} is not active. "
                    "Stop the stray daemon process and start the systemd service."
                )
            return

        if self.socket_path.exists():
            self.socket_path.unlink()

        self.daemon_log.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(
            self._systemctl_command("start", self.systemd_service),
            check=True,
        )

        deadline = time.time() + timeout_seconds
        while time.time() < deadline:
            if self.ping():
                return
            time.sleep(0.1)

        raise RuntimeError("Timed out waiting for the system daemon to start.")

    def boot(self, profile: str, **progress) -> dict:
        self.ensure_running()
        return self._request({"command": "boot", "profile": profile, **_progress_fields(progress)})

    def start(self, *, activate: bool, select_nodes: list[str], include_dependencies: bool, **progress) -> dict:
        return self._request(
            {
                "command": "start",
                "activate": activate,
                "select_nodes": select_nodes,
                "include_dependencies": include_dependencies,
                **_progress_fields(progress),
            }
        )

    # ``force`` (stop, restart, shutdown, service stop and restart): the
    # daemon refuses these in flight on real and opti_track; force overrides
    # only a vehicle state PX4 has not reported, never an armed or flying
    # aircraft (docs/supervision-and-process-management.md, "Refused in
    # flight"). An older daemon ignores the key.

    def stop(
        self,
        *,
        cleanup: bool,
        select_nodes: list[str],
        include_dependencies: bool,
        reason: str | None = None,
        force: bool = False,
        **progress,
    ) -> dict:
        request = {
            "command": "stop",
            "cleanup": cleanup,
            "select_nodes": select_nodes,
            "include_dependencies": include_dependencies,
            **_progress_fields(progress),
        }
        # Why the system stopped, for the daemon's own log; an older daemon
        # ignores the key.
        if reason:
            request["reason"] = reason
        if force:
            request["force"] = True
        return self._request(request)

    def restart(
        self, *, cold: bool, select_nodes: list[str], include_dependencies: bool, force: bool = False, **progress
    ) -> dict:
        request = {
            "command": "restart",
            "cold": cold,
            "select_nodes": select_nodes,
            "include_dependencies": include_dependencies,
            **_progress_fields(progress),
        }
        if force:
            request["force"] = True
        return self._request(request)

    def shutdown(
        self, *, select_nodes: list[str], include_dependencies: bool, force: bool = False, **progress
    ) -> dict:
        request = {
            "command": "shutdown",
            "select_nodes": select_nodes,
            "include_dependencies": include_dependencies,
            **_progress_fields(progress),
        }
        if force:
            request["force"] = True
        return self._request(request)

    def lifecycle_check(self, operation: str, *, force: bool = False, **fields) -> dict:
        """Whether the daemon would refuse ``operation`` now (in flight), without running it.

        ``operation`` is a lifecycle command or ``daemon_stop`` /
        ``daemon_restart`` (run by systemd, so the CLI and the Runtime API ask
        first). Answered at once: ``{"allowed": true, "refusals", "forced"}``;
        a refusal raises ``DaemonCommandRefused`` with the daemon's reply.
        ``announce=True`` (a daemon stop or restart about to be run) has the
        daemon log and record who asked, before systemd stops it.
        """
        request = {"command": "lifecycle_check", "operation": operation,
                   **{key: value for key, value in fields.items() if value is not None}}
        if force:
            request["force"] = True
        return self._request(request, timeout_sec=5.0)

    def lifecycle_progress(self, operation_id: str | None = None, *, since: int = 0, wait_sec: float = 0.0) -> dict:
        """``{"operation", "events", "seq"}``: a lifecycle operation's steps (a bounded long poll).

        ``operation_id`` None follows the running operation, else the latest
        one, and waits for the next when the latest has ended.
        """
        request = {"command": "lifecycle_progress", "since": int(since), "wait_sec": float(wait_sec)}
        if operation_id:
            request["operation_id"] = operation_id
        return self._request(request, timeout_sec=float(wait_sec) + 5.0)

    def lifecycle_progress_update(
        self, operation_id: str, *, steps: list[dict] | None = None, finish: dict | None = None
    ) -> dict:
        """Add a client's own steps to a held-open operation, and end it (``finish``)."""
        request: dict = {"command": "lifecycle_progress_update", "operation_id": operation_id, "steps": steps or []}
        if finish is not None:
            request["finish"] = finish
        return self._request(request, timeout_sec=5.0)

    def status(self) -> dict:
        return self._request({"command": "status"})

    def runtime_status(self) -> dict:
        """Read the daemon's constant-time command-gating snapshot."""
        return self._request({"command": "runtime_status"}, timeout_sec=2.0)

    def flight_data_status(self) -> dict:
        """The daemon's flight data status: open flight, recording, PX4 link,
        PX4 logs and storage (also ``flight_data`` in its status reply)."""
        result = self._request({"command": "flight_data_status"}, timeout_sec=2.0)
        if isinstance(result, dict) and isinstance(result.get("flight_data"), dict):
            return result["flight_data"]
        return result

    def flight_data_px4_download(
        self,
        flights: list[str],
        all_flights: bool = False,
        *,
        px4_logs: list | None = None,
        list_logs: bool = False,
        requester: dict | None = None,
    ) -> dict:
        """Ask the daemon to download these flights' PX4 logs still on PX4.

        ``px4_logs`` also names PX4 logs (selectors: latest, latest_flown, id,
        time), also logs of no flight; ``list_logs`` only lists PX4's logs.
        Answered at once with the daemon's reply as-is: ``{"ok": true,
        "result": {"request": {...}}}`` or ``{"ok": false, "code", "error"}``.
        """
        request = {"command": "flight_data_px4_download", "flights": list(flights), "all": bool(all_flights)}
        if px4_logs:
            request["px4_logs"] = list(px4_logs)
        if list_logs:
            request["list"] = True
        if requester:
            request["requester"] = requester
        try:
            return {"ok": True, "result": self._request(request, timeout_sec=5.0)}
        except DaemonCommandRefused as exc:
            return {"ok": False, "code": exc.code, "error": str(exc)}

    def flight_data_cut(self, note: str | None = None, *, requester: dict | None = None) -> dict:
        """Cut the open flight (``iii flight-data cut``, the GUI's "Cut flight").

        The daemon answers once the closed flight is complete (its bag's
        metadata written, up to about 30 s): ``{"ok": true, "result":
        {"closed", "opened"}}`` or ``{"ok": false, "code", "error"}`` (refused
        while armed, in the air or during a mission or custom operation).
        """
        request: dict = {"command": "flight_data_cut"}
        if note:
            request["note"] = str(note)
        if requester:
            request["requester"] = requester
        try:
            return {"ok": True, "result": self._request(request, timeout_sec=45.0)}
        except DaemonCommandRefused as exc:
            return {**exc.response, "ok": False, "code": exc.code, "error": str(exc)}

    def px4_reboot(self, *, force: bool = False, check: bool = False, requester: dict | None = None) -> dict:
        """Ask the daemon to reboot the flight controller (``check``: only its refusals).

        Answered at once with the daemon's reply as-is: ``{"ok": true,
        "result": {"allowed", "refusals", "px4_reboot", ...}}`` or ``{"ok":
        false, "code", "error", "refusals", ...}``.
        """
        request = {"command": "px4_reboot", "force": bool(force), "check": bool(check)}
        if requester:
            request["requester"] = requester
        try:
            return {"ok": True, "result": self._request(request, timeout_sec=5.0)}
        except DaemonCommandRefused as exc:
            return {**exc.response, "ok": False, "code": exc.code, "error": str(exc)}

    def px4_reboot_status(self) -> dict:
        """The running or last flight controller reboot."""
        result = self._request({"command": "px4_reboot_status"}, timeout_sec=2.0)
        if isinstance(result, dict) and isinstance(result.get("px4_reboot"), dict):
            return result["px4_reboot"]
        return result

    def record_request(
        self,
        action: str,
        *,
        outcome: str,
        arguments: dict | None = None,
        requester: dict | None = None,
        operation_id: str | None = None,
        error: str | None = None,
        timeout_sec: float = 2.0,
    ) -> dict:
        """Have the daemon log and record an action that does not pass through it.

        An MCP tool or a CLI command that changes the system or the vehicle
        directly (a PX4 command, a mission mode, a custom operation goal, a
        ROS service) names itself here: the daemon logs one line and writes
        ``system_request`` (``outcome`` ``started``) or
        ``system_request_result`` (``succeeded``, ``failed``) into the open
        flight. An older daemon answers "Unknown command".
        """
        request: dict = {"command": "record_request", "action": action, "outcome": outcome}
        if arguments:
            request["arguments"] = arguments
        if requester:
            request["requester"] = requester
        if operation_id:
            request["operation_id"] = operation_id
        if error:
            request["error"] = error
        return self._request(request, timeout_sec=timeout_sec)

    def list_nodes(self) -> list[str]:
        return self._request({"command": "list_nodes"})["managed_nodes"]

    def list_services(self) -> list[str]:
        return self._request({"command": "list_services"})["services"]

    def service_start(self, service_id: str, **progress) -> dict:
        return self._request({"command": "service_start", "service_id": service_id, **_progress_fields(progress)})

    def service_stop(self, service_id: str, *, force: bool = False, **progress) -> dict:
        request = {"command": "service_stop", "service_id": service_id, **_progress_fields(progress)}
        if force:
            request["force"] = True
        return self._request(request)

    def service_restart(self, service_id: str, *, force: bool = False, **progress) -> dict:
        request = {"command": "service_restart", "service_id": service_id, **_progress_fields(progress)}
        if force:
            request["force"] = True
        return self._request(request)

    def log_dir(self, entity_id: str) -> str:
        return self._request({"command": "log_dir", "entity_id": entity_id})["log_dir"]

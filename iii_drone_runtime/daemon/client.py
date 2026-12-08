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

    def details(self) -> dict:
        details = {"daemon_code": self.code}
        if self.px4_log is not None:
            details["px4_log"] = self.px4_log
        return details


class DaemonClient:
    """Client for the local daemon Unix-socket protocol.

    The daemon remains owned by `III-Drone-Supervision`; this runtime package
    owns the reusable transport/client surface used by `iii-runtime-api` and by
    the local CLI compatibility wrapper.
    """

    def __init__(self):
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

    def _request(self, payload: dict, timeout_sec: float | None = None) -> dict:
        timeout = self.request_timeout_sec if timeout_sec is None else timeout_sec
        payload = dict(payload)
        daemon_timeout = float(os.environ.get("III_SYSTEM_DAEMON_REQUEST_TIMEOUT_SEC", str(timeout)))
        payload.setdefault("daemon_timeout_sec", max(timeout, daemon_timeout))
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.settimeout(timeout)
            client.connect(str(self.socket_path))
            client.sendall((json.dumps(payload) + "\n").encode("utf-8"))
            data = b""
            try:
                while not data.endswith(b"\n"):
                    chunk = client.recv(4096)
                    if not chunk:
                        break
                    data += chunk
            except socket.timeout as exc:
                raise RuntimeError(
                    f"Timed out waiting for system daemon response to '{payload.get('command')}' after {timeout:.1f}s"
                ) from exc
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
        except Exception:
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

    def boot(self, profile: str) -> dict:
        self.ensure_running()
        return self._request({"command": "boot", "profile": profile})

    def start(self, *, activate: bool, select_nodes: list[str], include_dependencies: bool) -> dict:
        return self._request(
            {
                "command": "start",
                "activate": activate,
                "select_nodes": select_nodes,
                "include_dependencies": include_dependencies,
            }
        )

    def stop(
        self,
        *,
        cleanup: bool,
        select_nodes: list[str],
        include_dependencies: bool,
        reason: str | None = None,
    ) -> dict:
        request = {
            "command": "stop",
            "cleanup": cleanup,
            "select_nodes": select_nodes,
            "include_dependencies": include_dependencies,
        }
        # Why the system stopped, for the daemon's own log; an older daemon
        # ignores the key.
        if reason:
            request["reason"] = reason
        return self._request(request)

    def restart(self, *, cold: bool, select_nodes: list[str], include_dependencies: bool) -> dict:
        return self._request(
            {
                "command": "restart",
                "cold": cold,
                "select_nodes": select_nodes,
                "include_dependencies": include_dependencies,
            }
        )

    def shutdown(self, *, select_nodes: list[str], include_dependencies: bool) -> dict:
        return self._request(
            {
                "command": "shutdown",
                "select_nodes": select_nodes,
                "include_dependencies": include_dependencies,
            }
        )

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
        try:
            return {"ok": True, "result": self._request(request, timeout_sec=5.0)}
        except DaemonCommandRefused as exc:
            return {"ok": False, "code": exc.code, "error": str(exc)}

    def px4_reboot(self, *, force: bool = False, check: bool = False) -> dict:
        """Ask the daemon to reboot the flight controller (``check``: only its refusals).

        Answered at once with the daemon's reply as-is: ``{"ok": true,
        "result": {"allowed", "refusals", "px4_reboot", ...}}`` or ``{"ok":
        false, "code", "error", "refusals", ...}``.
        """
        request = {"command": "px4_reboot", "force": bool(force), "check": bool(check)}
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

    def list_nodes(self) -> list[str]:
        return self._request({"command": "list_nodes"})["managed_nodes"]

    def list_services(self) -> list[str]:
        return self._request({"command": "list_services"})["services"]

    def service_start(self, service_id: str) -> dict:
        return self._request({"command": "service_start", "service_id": service_id})

    def service_stop(self, service_id: str) -> dict:
        return self._request({"command": "service_stop", "service_id": service_id})

    def service_restart(self, service_id: str) -> dict:
        return self._request({"command": "service_restart", "service_id": service_id})

    def log_dir(self, entity_id: str) -> str:
        return self._request({"command": "log_dir", "entity_id": entity_id})["log_dir"]

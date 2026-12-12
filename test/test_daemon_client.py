import json
import os
import socketserver
import threading
from types import SimpleNamespace

from iii_drone_runtime.daemon.client import DaemonClient, DaemonCommandRefused


class _Handler(socketserver.StreamRequestHandler):
    def handle(self):
        request = json.loads(self.rfile.readline().decode("utf-8"))
        response = {"ok": True, "result": {"echo": request}}
        self.wfile.write((json.dumps(response) + "\n").encode("utf-8"))


def test_daemon_client_request_round_trip(tmp_path, monkeypatch):
    socket_path = tmp_path / "daemon.sock"
    monkeypatch.setenv("III_SYSTEM_RUNTIME_DIR", str(tmp_path))
    monkeypatch.setenv("III_SYSTEM_DAEMON_SOCKET", str(socket_path))
    monkeypatch.delenv("III_SYSTEM_DAEMON_REQUEST_TIMEOUT_SEC", raising=False)
    monkeypatch.delenv("III_SYSTEM_DAEMON_CLIENT_TIMEOUT_SEC", raising=False)

    server = socketserver.ThreadingUnixStreamServer(str(socket_path), _Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()

    try:
        client = DaemonClient()
        result = client._request({"command": "status"})
        # A read names no requester.
        assert result["echo"] == {"command": "status", "daemon_timeout_sec": client.request_timeout_sec}
        assert client.ping()
        echo = client.service_start("micro_ros_agent")["echo"]
        # A state-changing request names this process as its requester (docs/flight-data.md "Requests").
        requester = echo.pop("requester")
        assert requester["pid"] == os.getpid() and requester["kind"] in ("script", "cli", "mcp")
        assert echo == {
            "command": "service_start",
            "service_id": "micro_ros_agent",
            "daemon_timeout_sec": client.request_timeout_sec,
        }
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=1.0)


def test_ensure_running_starts_systemd_daemon_service(tmp_path, monkeypatch):
    socket_path = tmp_path / "daemon.sock"
    log_path = tmp_path / "daemon.log"
    monkeypatch.setenv("III_SYSTEM_RUNTIME_DIR", str(tmp_path))
    monkeypatch.setenv("III_SYSTEM_DAEMON_SOCKET", str(socket_path))
    monkeypatch.setenv("III_SYSTEM_DAEMON_LOG", str(log_path))
    monkeypatch.setenv("III_SYSTEMD_DAEMON_SERVICE", "test-iii-daemon.service")

    client = DaemonClient()
    calls = []
    ping_results = iter([False, True])

    monkeypatch.setattr(client, "ping", lambda: next(ping_results))
    monkeypatch.setattr(client, "_assert_systemd_available", lambda: None)

    def fake_run(cmd, **kwargs):
        calls.append((cmd, kwargs))
        socket_path.touch()
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr("iii_drone_runtime.daemon.client.subprocess.run", fake_run)

    client.ensure_running(timeout_seconds=0.2)

    assert calls
    assert calls[0][0][-3:] == ["systemctl", "start", "test-iii-daemon.service"]


def test_stop_sends_a_reason_only_when_given(tmp_path, monkeypatch):
    socket_path = tmp_path / "daemon.sock"
    monkeypatch.setenv("III_SYSTEM_RUNTIME_DIR", str(tmp_path))
    monkeypatch.setenv("III_SYSTEM_DAEMON_SOCKET", str(socket_path))
    server = socketserver.ThreadingUnixStreamServer(str(socket_path), _Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        client = DaemonClient()
        plain = client.stop(cleanup=True, select_nodes=[], include_dependencies=False)["echo"]
        assert "reason" not in plain
        reasoned = client.stop(
            cleanup=True, select_nodes=[], include_dependencies=False, reason="operator stop"
        )["echo"]
        assert reasoned["reason"] == "operator stop"
        assert reasoned["command"] == "stop"
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=1.0)


class _FlightDataHandler(socketserver.StreamRequestHandler):
    def handle(self):
        request = json.loads(self.rfile.readline().decode("utf-8"))
        if request["command"] == "flight_data_status":
            response = {"ok": True, "result": {"root": "/r", "profile": "opti_track", "flight": None}}
        else:
            response = {
                "ok": False,
                "code": "PX4_LOG_DOWNLOAD_IN_PROGRESS",
                "error": "PX4 log 2026-12-02_14-03-01Z.ulg still downloading: 40 %, about 42 s left",
                "px4_log": {"blocking": True, "file": "2026-12-02_14-03-01Z.ulg", "progress": 0.4},
            }
        self.wfile.write((json.dumps(response) + "\n").encode("utf-8"))


def test_flight_data_status_and_a_coded_refusal(tmp_path, monkeypatch):
    socket_path = tmp_path / "daemon.sock"
    monkeypatch.setenv("III_SYSTEM_RUNTIME_DIR", str(tmp_path))
    monkeypatch.setenv("III_SYSTEM_DAEMON_SOCKET", str(socket_path))
    server = socketserver.ThreadingUnixStreamServer(str(socket_path), _FlightDataHandler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        client = DaemonClient()
        assert client.flight_data_status() == {"root": "/r", "profile": "opti_track", "flight": None}
        try:
            client.restart(cold=False, select_nodes=[], include_dependencies=False)
        except DaemonCommandRefused as exc:
            assert isinstance(exc, RuntimeError)
            assert exc.code == "PX4_LOG_DOWNLOAD_IN_PROGRESS"
            assert "42 s left" in str(exc)
            assert exc.px4_log["file"] == "2026-12-02_14-03-01Z.ulg"
            assert exc.details() == {"daemon_code": "PX4_LOG_DOWNLOAD_IN_PROGRESS", "px4_log": exc.px4_log}
        else:
            raise AssertionError("a coded refusal must raise DaemonCommandRefused")
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=1.0)


class _RebootHandler(socketserver.StreamRequestHandler):
    def handle(self):
        request = json.loads(self.rfile.readline().decode("utf-8"))
        refusal = {"code": "III_RUNNING", "reason": "III's flight stack is running", "resolve": "stop III",
                   "overridable": False}
        if request["command"] == "px4_reboot_status":
            response = {"ok": True, "result": {"px4_reboot": {"active": True, "state": "returning", "id": 3}}}
        elif request.get("check"):
            response = {"ok": True, "result": {"allowed": False, "refusals": [refusal], "iii_running": ["a"]}}
        elif request.get("force"):
            response = {"ok": True, "result": {"allowed": True, "refusals": [], "px4_reboot": {"state": "sending"}}}
        else:
            response = {"ok": False, "code": "PX4_REBOOT_REFUSED", "error": refusal["reason"],
                        "refusals": [refusal], "iii_running": ["a"]}
        self.wfile.write((json.dumps(response) + "\n").encode("utf-8"))


def test_px4_reboot_requests_and_refusals_come_back_as_replies(tmp_path, monkeypatch):
    socket_path = tmp_path / "daemon.sock"
    monkeypatch.setenv("III_SYSTEM_RUNTIME_DIR", str(tmp_path))
    monkeypatch.setenv("III_SYSTEM_DAEMON_SOCKET", str(socket_path))
    server = socketserver.ThreadingUnixStreamServer(str(socket_path), _RebootHandler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        client = DaemonClient()
        check = client.px4_reboot(check=True)
        assert check["ok"] is True and check["result"]["allowed"] is False
        refused = client.px4_reboot()
        assert refused["ok"] is False and refused["code"] == "PX4_REBOOT_REFUSED"
        assert refused["refusals"][0]["code"] == "III_RUNNING" and refused["iii_running"] == ["a"]
        assert client.px4_reboot(force=True)["result"]["px4_reboot"] == {"state": "sending"}
        assert client.px4_reboot_status() == {"active": True, "state": "returning", "id": 3}
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=1.0)


class _Px4DownloadHandler(socketserver.StreamRequestHandler):
    requests: list = []

    def handle(self):
        request = json.loads(self.rfile.readline().decode("utf-8"))
        request.pop("daemon_timeout_sec", None)
        type(self).requests.append(request)
        if request.get("px4_logs"):
            response = {"ok": False, "code": "PX4_LOG_ARMING_CHECK_NOT_RUNNING", "error": "boot and start III"}
        else:
            response = {"ok": True, "result": {"request": {"id": "1", "kind": "list" if request.get("list") else
                                                           "download", "state": "queued"}}}
        self.wfile.write((json.dumps(response) + "\n").encode("utf-8"))


def test_a_px4_log_request_names_logs_or_only_lists(tmp_path, monkeypatch):
    socket_path = tmp_path / "daemon.sock"
    monkeypatch.setenv("III_SYSTEM_RUNTIME_DIR", str(tmp_path))
    monkeypatch.setenv("III_SYSTEM_DAEMON_SOCKET", str(socket_path))
    _Px4DownloadHandler.requests = []
    server = socketserver.ThreadingUnixStreamServer(str(socket_path), _Px4DownloadHandler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        client = DaemonClient(requester={"kind": "cli", "pid": 7})
        listed = client.flight_data_px4_download([], list_logs=True)
        assert listed["ok"] is True and listed["result"]["request"]["kind"] == "list"
        refused = client.flight_data_px4_download([], px4_logs=[{"kind": "latest_flown"}])
        assert refused == {"ok": False, "code": "PX4_LOG_ARMING_CHECK_NOT_RUNNING", "error": "boot and start III"}
        client.flight_data_px4_download(["2026-12-02_14-02-10Z"])
        cli = {"requester": {"kind": "cli", "pid": 7}}
        assert _Px4DownloadHandler.requests == [
            {"command": "flight_data_px4_download", "flights": [], "all": False, "list": True, **cli},
            {"command": "flight_data_px4_download", "flights": [], "all": False,
             "px4_logs": [{"kind": "latest_flown"}], **cli},
            {"command": "flight_data_px4_download", "flights": ["2026-12-02_14-02-10Z"], "all": False, **cli},
        ]
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=1.0)


def test_lifecycle_requests_carry_their_operation_and_the_progress_is_a_long_poll(tmp_path, monkeypatch):
    socket_path = tmp_path / "daemon.sock"
    monkeypatch.setenv("III_SYSTEM_RUNTIME_DIR", str(tmp_path))
    monkeypatch.setenv("III_SYSTEM_DAEMON_SOCKET", str(socket_path))
    server = socketserver.ThreadingUnixStreamServer(str(socket_path), _Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        client = DaemonClient()
        restart = client.restart(cold=True, select_nodes=[], include_dependencies=False,
                                 operation_id="op-7", source="cli", title=None, hold_open=False)["echo"]
        # Only the fields given: an unset title or hold_open is not sent.
        assert restart["operation_id"] == "op-7" and restart["source"] == "cli"
        assert "title" not in restart and "hold_open" not in restart
        assert "operation_id" not in client.start(activate=True, select_nodes=[], include_dependencies=False)["echo"]
        follow = client.lifecycle_progress("op-7", since=12, wait_sec=8.0)["echo"]
        assert follow == {"command": "lifecycle_progress", "operation_id": "op-7", "since": 12, "wait_sec": 8.0,
                          "daemon_timeout_sec": 13.0}
        latest = client.lifecycle_progress()["echo"]
        assert "operation_id" not in latest
        update = client.lifecycle_progress_update("op-7", steps=[{"key": "confirm", "state": "done"}],
                                                  finish={"ok": True})["echo"]
        assert update["command"] == "lifecycle_progress_update" and update["finish"] == {"ok": True}
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=1.0)



def _slow_boot_server(socket_path, *, progressing: bool, boot_s: float):
    import time as _time

    state = {"seq": 0}

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            request = json.loads(self.rfile.readline().decode("utf-8"))
            if request["command"] == "lifecycle_progress":
                if progressing:
                    state["seq"] += 1
                result = {"operation": None, "events": [], "seq": state["seq"]}
            elif request["command"] == "boot":
                _time.sleep(boot_s)
                result = {"booted": True}
            else:
                result = {"echo": request}
            self.wfile.write((json.dumps({"ok": True, "result": result}) + "\n").encode("utf-8"))

    server = socketserver.ThreadingUnixStreamServer(str(socket_path), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, thread


def _boot_with(tmp_path, monkeypatch, *, progressing: bool):
    socket_path = tmp_path / "daemon.sock"
    monkeypatch.setenv("III_SYSTEM_RUNTIME_DIR", str(tmp_path))
    monkeypatch.setenv("III_SYSTEM_DAEMON_SOCKET", str(socket_path))
    # The 240 s of the workstation boot, scaled down: the boot takes four times as long.
    monkeypatch.setenv("III_SYSTEM_DAEMON_CLIENT_TIMEOUT_SEC", "0.3")
    server, thread = _slow_boot_server(socket_path, progressing=progressing, boot_s=1.2)
    try:
        client = DaemonClient()
        monkeypatch.setattr(client, "ensure_running", lambda *args, **kwargs: None)
        return client.boot("sim")
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2.0)


def test_a_boot_longer_than_the_client_timeout_succeeds_while_the_daemon_makes_progress(tmp_path, monkeypatch):
    # Workstation 2026-12-10: "Boot succeeded in 254.3 s" after the CLI had
    # reported FAILED at 240 s.
    assert _boot_with(tmp_path, monkeypatch, progressing=True) == {"booted": True}


def test_a_boot_without_progress_times_out_on_the_stall(tmp_path, monkeypatch):
    import pytest

    with pytest.raises(RuntimeError, match="made no progress for 0.3s"):
        _boot_with(tmp_path, monkeypatch, progressing=False)

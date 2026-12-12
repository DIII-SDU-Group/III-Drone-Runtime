"""Who asked the Runtime API: its decision lines and the daemon requests name the
requester (docs/flight-data.md "Requests")."""

import json
import logging
import socketserver
import threading

from fastapi import FastAPI
from fastapi.testclient import TestClient

from iii_drone_contracts import EventSource, requester as requester_info
from iii_drone_runtime.api import requesters
from iii_drone_runtime.api.events import RuntimeEventLog
from iii_drone_runtime.daemon.client import DaemonClient

CLI = {"kind": "cli", "user": "ffn", "host": "field-laptop", "pid": 33,
       "command_line": "/home/ffn/.local/bin/iii system shutdown"}


def _app(event_log):
    app = FastAPI()
    app.add_middleware(requesters.RequesterMiddleware)

    @app.post("/decide")
    def decide() -> dict:
        requesters.note_command("remote-cli", "cli-1")
        event_log.record_command_decision(command_id="runtime.shutdown", request_id="cli-1", accepted=True,
                                          reason=None, source=EventSource.RUNTIME, client_label="remote-cli")
        return {"daemon": requesters.for_daemon()}

    return app


def test_a_decision_names_the_requester_and_the_daemon_gets_it_relayed(caplog, monkeypatch):
    monkeypatch.setattr(logging.getLogger("iii_drone_runtime.events"), "propagate", True)
    caplog.set_level(logging.INFO, logger="iii_drone_runtime.events")
    event_log = RuntimeEventLog()
    client = TestClient(_app(event_log))

    reply = client.post("/decide", headers={requester_info.HEADER: requester_info.encode(CLI),
                                            "X-Forwarded-For": "10.0.0.7, 172.17.0.1"}).json()

    relayed = reply["daemon"]
    assert relayed["kind"] == "cli" and relayed["pid"] == 33 and relayed["via"] == "runtime_api"
    assert relayed["client"] == "remote-cli" and relayed["request_id"] == "cli-1"
    assert relayed["address"] == "10.0.0.7"
    lines = [r.getMessage() for r in caplog.records if r.name == "iii_drone_runtime.events"]
    assert lines == ["command accepted: runtime.shutdown (request cli-1, client remote-cli, by cli from 10.0.0.7 "
                     "ffn@field-laptop pid 33 \"/home/ffn/.local/bin/iii system shutdown\")"]
    decision = event_log.recent()[-1]
    assert decision.details["requester"]["pid"] == 33


def test_a_browser_without_a_header_is_the_gui_at_its_address():
    event_log = RuntimeEventLog()
    app = FastAPI()
    app.add_middleware(requesters.RequesterMiddleware)

    @app.post("/gui")
    def gui() -> dict:
        requesters.note_command("iii-gc-v2-browser", "r-9")
        return {"daemon": requesters.for_daemon()}

    relayed = TestClient(app).post("/gui").json()["daemon"]
    assert relayed["kind"] == "gui" and relayed["client"] == "iii-gc-v2-browser" and relayed["request_id"] == "r-9"
    del event_log


def test_outside_a_request_nothing_is_relayed_and_no_requester_is_logged(caplog, monkeypatch):
    monkeypatch.setattr(logging.getLogger("iii_drone_runtime.events"), "propagate", True)
    caplog.set_level(logging.INFO, logger="iii_drone_runtime.events")
    assert requesters.for_daemon() is None
    RuntimeEventLog().record_command_decision(command_id="x", request_id="r", accepted=True, reason=None)
    assert [r.getMessage() for r in caplog.records] == ["command accepted: x (request r, client -)"]


def test_an_invalid_header_is_ignored():
    scope = {"headers": [(b"x-iii-requester", b"{not json")], "client": ("1.2.3.4", 5)}
    assert requesters.from_scope(scope) == {"address": "1.2.3.4"}


class _Echo(socketserver.StreamRequestHandler):
    requests: list = []

    def handle(self):
        request = json.loads(self.rfile.readline().decode("utf-8"))
        type(self).requests.append(request)
        self.wfile.write((json.dumps({"ok": True, "result": {}}) + "\n").encode("utf-8"))


def test_the_daemon_client_names_the_provided_requester_on_state_changing_requests(tmp_path, monkeypatch):
    socket_path = tmp_path / "daemon.sock"
    monkeypatch.setenv("III_SYSTEM_RUNTIME_DIR", str(tmp_path))
    monkeypatch.setenv("III_SYSTEM_DAEMON_SOCKET", str(socket_path))
    _Echo.requests = []
    server = socketserver.ThreadingUnixStreamServer(str(socket_path), _Echo)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        provided = {"kind": "gui", "via": "runtime_api"}
        client = DaemonClient(requester={"kind": "runtime_api", "pid": 1}, requester_provider=lambda: provided)
        client._request({"command": "status"}, timeout_sec=2.0)
        client.px4_reboot(check=False)
        client.requester_provider = lambda: None
        client.lifecycle_check("daemon_restart", announce=True, operation_id="op-1")
        client.record_request("px4.land", outcome="started", arguments={"x": 1}, operation_id="mcp-1")
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=1.0)
    status, reboot, check, recorded = _Echo.requests
    assert "requester" not in status
    assert reboot["requester"] == provided
    assert check["requester"] == {"kind": "runtime_api", "pid": 1}
    assert check["announce"] is True and check["operation_id"] == "op-1"
    assert recorded["command"] == "record_request" and recorded["action"] == "px4.land"
    assert recorded["arguments"] == {"x": 1} and recorded["outcome"] == "started"

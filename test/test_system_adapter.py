from fastapi.testclient import TestClient

from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.system_adapter import RuntimeSystemAdapter


class _FakeDaemonClient:
    def __init__(self, *, ping=True):
        self._ping = ping
        self.calls = []

    def ping(self):
        return self._ping

    def status(self):
        self.calls.append(("status",))
        return {"booted": True, "managed_nodes": {"node-a": "active", "node-b": "active"}}

    def runtime_status(self):
        if not self._ping:
            raise RuntimeError("daemon unavailable")
        self.calls.append(("runtime_status",))
        return {"booted": True, "active": True}

    def list_nodes(self):
        self.calls.append(("list_nodes",))
        return ["node-a"]

    def list_services(self):
        self.calls.append(("list_services",))
        return ["micro_ros_agent"]

    def log_dir(self, entity_id):
        self.calls.append(("log_dir", entity_id))
        return f"/tmp/{entity_id}"


class _FakeSystemd:
    def __init__(self, *, active=False):
        self.active = active
        self.calls = []

    def is_active(self, service):
        self.calls.append(("is_active", service))
        return self.active

    def start(self, service):
        self.calls.append(("start", service))
        self.active = True

    def restart(self, service):
        self.calls.append(("restart", service))
        self.active = True


def test_system_adapter_reports_api_daemon_socket_and_boot_state():
    adapter = RuntimeSystemAdapter(
        daemon_client=_FakeDaemonClient(ping=True),
        systemd=_FakeSystemd(active=True),
        daemon_service="iii-system-daemon.service",
    )

    status = adapter.status()

    assert status.api_state == "up"
    assert status.daemon_systemd_state == "active"
    assert status.daemon_socket_state == "responding"
    assert status.runtime_booted is True
    assert status.system_active is True


def test_system_adapter_remains_up_when_daemon_down():
    adapter = RuntimeSystemAdapter(
        daemon_client=_FakeDaemonClient(ping=False),
        systemd=_FakeSystemd(active=False),
    )

    status = adapter.status()

    assert status.api_state == "up"
    assert status.daemon_systemd_state == "inactive"
    assert status.daemon_socket_state == "unavailable"
    assert status.runtime_booted is None
    assert status.error == "daemon unavailable"


def test_system_adapter_start_restart_and_daemon_calls():
    daemon = _FakeDaemonClient(ping=True)
    systemd = _FakeSystemd(active=False)
    adapter = RuntimeSystemAdapter(daemon_client=daemon, systemd=systemd, daemon_service="test.service")

    assert adapter.start_daemon().daemon_systemd_state == "active"
    assert adapter.restart_daemon().daemon_systemd_state == "active"
    assert adapter.list_nodes() == ["node-a"]
    assert adapter.list_services() == ["micro_ros_agent"]
    assert adapter.log_dir("node-a") == "/tmp/node-a"
    assert ("start", "test.service") in systemd.calls
    assert ("restart", "test.service") in systemd.calls


def test_runtime_api_exposes_system_adapter_routes():
    adapter = RuntimeSystemAdapter(
        daemon_client=_FakeDaemonClient(ping=True),
        systemd=_FakeSystemd(active=True),
    )
    client = TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="test-runtime",
                runtime_name="Test Runtime",
            ),
            system_adapter=adapter,
        )
    )
    assert client.get("/runtime/status").json()["api_state"] == "up"
    assert client.post("/runtime/daemon/start").json()["daemon_systemd_state"] == "active"
    assert client.get("/runtime/daemon/nodes").json()["managed_nodes"] == ["node-a"]
    assert client.get("/runtime/daemon/services").json()["services"] == ["micro_ros_agent"]
    assert client.get("/runtime/daemon/log-dir/node-a").json()["log_dir"] == "/tmp/node-a"


def test_subprocess_systemd_runner_reuses_is_active_briefly_and_forgets_on_start(monkeypatch):
    import subprocess
    from types import SimpleNamespace

    from iii_drone_runtime.api.system_adapter import SubprocessSystemdRunner

    calls = []

    def run(command, check=False):
        del check
        calls.append(command)
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr(subprocess, "run", run)
    now = [0.0]
    runner = SubprocessSystemdRunner(clock=lambda: now[0])
    assert runner.is_active("iii-system-daemon.service")
    assert runner.is_active("iii-system-daemon.service")
    assert len(calls) == 1
    now[0] = 1.5
    assert runner.is_active("iii-system-daemon.service")
    assert len(calls) == 2
    runner.restart("iii-system-daemon.service")
    assert runner.is_active("iii-system-daemon.service")
    assert [command[:2] for command in calls].count(["systemctl", "is-active"]) == 3


def test_system_adapter_classifies_iii_and_reports_the_log_session(tmp_path):
    class _Daemon(_FakeDaemonClient):
        def __init__(self, snapshot):
            super().__init__()
            self.snapshot = snapshot

        def runtime_status(self):
            return self.snapshot

    session = tmp_path / "2026-12-01" / "2026-12-01_14-15-02Z"
    (session / "pose_relay").mkdir(parents=True)
    stopped = {
        "booted": True,
        "active": False,
        "processes": {"pose_relay": {"alive": True, "desired_active": False}},
        "services": {"agent": {"alive": False}},
        "session_id": "2026-12-01_14-15-02Z",
        "session_dir": str(session),
    }
    adapter = RuntimeSystemAdapter(daemon_client=_Daemon(stopped), systemd=_FakeSystemd(active=True))
    status = adapter.status()
    assert status.iii_state == "stopped"
    assert status.log_session_id == "2026-12-01_14-15-02Z"
    assert status.as_dict()["log_session_dir"] == str(session)
    # An entity's logs are the session's when it holds them, else the daemon's.
    assert adapter.log_dir("pose_relay", session_dir=session) == str(session / "pose_relay")
    assert adapter.log_dir("mission_executor", session_dir=session) == "/tmp/mission_executor"
    assert adapter.log_dir("../etc", session_dir=session) == "/tmp/../etc"

    nested = {"booted": True, "active": True, "session": {"id": "s-1", "dir": "/x/s-1"}}
    status = RuntimeSystemAdapter(daemon_client=_Daemon(nested), systemd=_FakeSystemd(active=True)).status()
    assert (status.iii_state, status.log_session_id, status.log_session_dir) == ("running", "s-1", "/x/s-1")

    down = RuntimeSystemAdapter(daemon_client=_FakeDaemonClient(ping=False), systemd=_FakeSystemd(active=False))
    assert down.status().iii_state == "stopped"
    hung = RuntimeSystemAdapter(daemon_client=_FakeDaemonClient(ping=False), systemd=_FakeSystemd(active=True))
    assert hung.status().iii_state == "unknown"

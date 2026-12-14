"""The daemon's lifecycle operations reach the GUI live and the remote CLI on request.

Items 8 and 9 of the 2026-12-08 field follow-ups: a GUI restart could only be
followed by polling ``iii system status``. The Runtime API follows the
daemon's operation (``lifecycle_progress``) and publishes each snapshot in the
system domain over the WebSocket; a reloaded GUI gets the running operation in
its first snapshot. Lifecycle commands name the operation after their request.
"""

import threading
import time
from types import SimpleNamespace

from fastapi.testclient import TestClient

from iii_drone_contracts import CommandRequest
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.events import RuntimeEventLog
from iii_drone_runtime.api.lifecycle_progress import LOST_AFTER_SECONDS, LifecycleProgressMonitor
from iii_drone_runtime.api.px4_adapter import PersistentPx4CommandAdapter
from iii_drone_runtime.api.runtime_commands import RuntimeCommandHandlers, lifecycle_source
from iii_drone_runtime.api.state_bus import RuntimeStateBus
from iii_drone_runtime.api.system_adapter import RuntimeSystemStatus
from iii_drone_runtime.daemon.progress import follow_operation
from iii_drone_runtime.ros_lifecycle import RuntimeRosExecutor


def _operation(state="running", seq=1, steps=None, op_id="op-1", title="Restart (cold)"):
    return {
        "schema": "iii.lifecycle-operation/v1",
        "id": op_id,
        "command": "restart",
        "title": title,
        "state": state,
        "source": "gui",
        "elapsed_s": 3.5,
        "phases": ["Shut down", "Boot"],
        "steps": steps if steps is not None else [
            {"id": "Shut down/tf", "label": "tf", "phase": "Shut down", "state": "done", "detail": "finalized",
             "elapsed_s": 0.4},
            {"id": "Boot/service:micro_ros_agent", "label": "DDS agent (micro_ros_agent)", "phase": "Boot",
             "state": "running", "detail": "waiting for topic(s): /fmu/out/vehicle_status", "elapsed_s": 1.2},
        ],
        "seq": seq,
    }


class _ProgressDaemon:
    """A daemon client that serves scripted ``lifecycle_progress`` replies."""

    def __init__(self, replies):
        self.replies = list(replies)
        self.calls = []

    def lifecycle_progress(self, operation_id=None, *, since=0, wait_sec=0.0):
        self.calls.append((operation_id, since, wait_sec))
        if not self.replies:
            time.sleep(min(wait_sec, 0.05))
            return {"operation": None, "events": [], "seq": since}
        reply = self.replies.pop(0)
        if isinstance(reply, Exception):
            raise reply
        return reply


# -- the monitor ----------------------------------------------------------------------------


def test_the_monitor_publishes_each_new_snapshot_once():
    published = []
    daemon = _ProgressDaemon([
        {"operation": _operation(seq=3), "events": [{"seq": 3}], "seq": 3},
        {"operation": _operation(seq=3), "events": [], "seq": 3},
        {"operation": _operation(state="succeeded", seq=9), "events": [{"seq": 9}], "seq": 9},
    ])
    monitor = LifecycleProgressMonitor(daemon, on_change=published.append)
    since = monitor.poll_once(0)
    since = monitor.poll_once(since)
    since = monitor.poll_once(since)
    assert since == 9
    assert [operation.state for operation in published] == ["running", "succeeded"]
    assert monitor.latest().state == "succeeded"
    # It follows "the running or latest" operation with the daemon's long poll.
    assert [call[0] for call in daemon.calls] == [None, None, None]
    assert daemon.calls[1][1] == 3


def test_a_running_operation_whose_daemon_stops_answering_is_failed_not_left_running():
    published = []
    monitor = LifecycleProgressMonitor(_ProgressDaemon([
        {"operation": _operation(), "events": [{"seq": 1}], "seq": 1},
    ]), on_change=published.append)
    monitor.poll_once(0)
    monitor.daemon_unanswered("connection refused", now=100.0)
    assert monitor.latest().state == "running"  # one miss is no loss
    monitor.daemon_unanswered("connection refused", now=100.0 + LOST_AFTER_SECONDS + 0.1)
    lost = monitor.latest()
    assert lost.state == "failed" and "stopped answering" in lost.error
    # A daemon that restarted and ran nothing yet: no operation.
    monitor._client.replies.append({"operation": None, "events": [], "seq": 0})
    monitor.poll_once(0)
    assert monitor.latest() is None and published[-1] is None


def test_follow_operation_follows_a_named_operation_to_its_end_and_survives_a_restarting_daemon():
    daemon = _ProgressDaemon([
        RuntimeError("Timed out waiting for system daemon response"),
        {"operation": _operation(seq=2), "events": [{"seq": 2}], "seq": 2},
        {"operation": _operation(state="failed", seq=5), "events": [{"seq": 5}], "seq": 5},
    ])
    seen = []
    last = follow_operation(daemon.lifecycle_progress, "op-1", on_operation=seen.append, retry_sec=0.0,
                            sleep=lambda _s: None)
    assert [operation["state"] for operation in seen] == ["running", "failed"]
    assert last["state"] == "failed"
    # An older daemon without the command ends the follow quietly.
    old = _ProgressDaemon([RuntimeError("Unknown command: lifecycle_progress")])
    assert follow_operation(old.lifecycle_progress, "x", on_operation=seen.append) is None


# -- lifecycle commands name their operation -------------------------------------------------


class _LifecycleDaemon:
    def __init__(self):
        self.calls = []
        self.updates = []

    def restart(self, *, cold, select_nodes, include_dependencies, **progress):
        self.calls.append(("restart", cold, progress))
        return {"success": True}

    def start(self, *, activate, select_nodes, include_dependencies, **progress):
        self.calls.append(("start", activate, progress))
        return {"success": True}

    def stop(self, **kwargs):
        self.calls.append(("stop", kwargs))
        return {"success": True}

    def status(self):
        return {"booted": True}

    def lifecycle_progress_update(self, operation_id, *, steps=None, finish=None):
        self.updates.append((operation_id, steps, finish))
        return {"operation": {}}


class _OldDaemon:
    """A daemon client without the progress fields: commands still work."""

    def __init__(self):
        self.calls = []

    def restart(self, *, cold, select_nodes, include_dependencies):
        self.calls.append(("restart", cold))
        return {"success": True}


def _request(command_id, parameters=None, *, client_label="operator"):
    return CommandRequest(request_id="req-42", command_id=command_id, parameters=parameters or {},
                          client_label=client_label)


def test_a_lifecycle_command_names_its_operation_after_the_request():
    daemon = _LifecycleDaemon()
    handlers = RuntimeCommandHandlers(daemon_client=daemon, event_log=RuntimeEventLog())
    response = handlers.handle(_request("runtime.restart", {"cold": True}))
    assert response.accepted
    assert daemon.calls == [("restart", True, {"operation_id": "req-42", "source": "gui"})]
    assert lifecycle_source("remote-cli") == "cli" and lifecycle_source(None) == "runtime-api"

    old = _OldDaemon()
    response = RuntimeCommandHandlers(daemon_client=old, event_log=RuntimeEventLog()).handle(
        _request("runtime.restart", {"cold": False})
    )
    assert response.accepted and old.calls == [("restart", False)]


def test_apply_pending_constants_is_one_operation_ending_with_the_confirmation():
    daemon = _LifecycleDaemon()
    status = SimpleNamespace(configuration_server_available=True, pending_restart=True)
    manifests = [SimpleNamespace(status=status),
                 SimpleNamespace(status=SimpleNamespace(configuration_server_available=True, pending_restart=False))]
    configuration = SimpleNamespace(
        manifest=lambda: manifests.pop(0),
        parameter_cold_restart_permission=lambda: SimpleNamespace(allowed=True, reasons=[]),
        activate_pending_boot_parameters=lambda: {"confirmed": 3},
    )
    handlers = RuntimeCommandHandlers(daemon_client=daemon, event_log=RuntimeEventLog(),
                                      configuration_controller=configuration)
    response = handlers.handle(_request("runtime.parameter_cold_restart"))
    assert response.accepted, response.message
    name, cold, progress = daemon.calls[0]
    assert (name, cold) == ("restart", True)
    assert progress == {"operation_id": "req-42", "source": "gui", "title": "Apply pending constants",
                        "hold_open": True}
    states = [(steps[0]["state"], finish) for _id, steps, finish in daemon.updates]
    assert states[0] == ("running", None)
    assert states[-1][0] == "done" and states[-1][1]["ok"] is True
    assert all(operation_id == "req-42" for operation_id, _steps, _finish in daemon.updates)


# -- the API: the GUI's system domain and the remote CLI's route ---------------------------------


class _CaptureWebSocket:
    def __init__(self):
        self.messages = []

    async def send_json(self, message):
        self.messages.append(message)

    def system_operations(self):
        return [
            message["payload"]["state"].get("lifecycle_operation")
            for message in list(self.messages)
            if message["message_type"] == "patch" and message["payload"]["domain"] == "system"
        ]


class _System:
    def __init__(self, daemon):
        self.daemon_client = daemon

    def status(self):
        return RuntimeSystemStatus(api_state="up", daemon_systemd_state="active", daemon_socket_state="responding",
                                   runtime_booted=True, system_active=False)


class _LiveDaemon:
    """Serves the running operation, then its end, as the long poll would."""

    def __init__(self):
        self.step = threading.Event()
        self.seq = 1

    def lifecycle_progress(self, operation_id=None, *, since=0, wait_sec=0.0):
        if since >= 2:
            time.sleep(min(wait_sec, 0.05))
            return {"operation": _operation(state="succeeded", seq=2), "events": [], "seq": 2}
        if since >= 1:
            if not self.step.wait(min(wait_sec, 0.05) or 0.01):
                return {"operation": _operation(seq=1), "events": [], "seq": 1}
            return {"operation": _operation(state="succeeded", seq=2), "events": [{"seq": 2}], "seq": 2}
        return {"operation": _operation(seq=1), "events": [{"seq": 1}], "seq": 1}


def _wait_for(predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError("condition was not reached before timeout")


def test_the_gui_gets_each_step_as_a_system_patch_and_a_reload_finds_the_running_operation():
    daemon = _LiveDaemon()
    capture = _CaptureWebSocket()
    state_bus = RuntimeStateBus()
    state_bus.active_websocket = capture
    app = create_app(
        settings=RuntimeApiSettings(runtime_id="test-runtime", runtime_name="Test Runtime"),
        state_bus=state_bus,
        px4_adapter=PersistentPx4CommandAdapter(endpoint="udp://disabled", enabled=False),
        ros_executor=RuntimeRosExecutor(rclpy_module=None),
        system_adapter=_System(daemon),
    )
    with TestClient(app) as client:
        _wait_for(lambda: any(op and op["state"] == "running" for op in capture.system_operations()))
        running = next(op for op in capture.system_operations() if op and op["state"] == "running")
        steps = {step["id"]: step for step in running["steps"]}
        assert steps["Boot/service:micro_ros_agent"]["state"] == "running"
        assert steps["Shut down/tf"]["detail"] == "finalized"
        # A reload: the first snapshot carries the running operation.
        assert state_bus.snapshot.system.lifecycle_operation.state == "running"
        assert client.get("/system/lifecycle").json()["operation"]["id"] == "op-1"
        daemon.step.set()
        _wait_for(lambda: any(op and op["state"] == "succeeded" for op in capture.system_operations()))
        # The remote CLI's long poll passes through.
        reply = client.get("/cli/system/lifecycle", params={"operation_id": "op-1", "since": 0}).json()
        assert reply["operation"]["id"] == "op-1"


def test_the_remote_cli_route_reports_an_unavailable_daemon():
    class _Down:
        def lifecycle_progress(self, *args, **kwargs):
            raise RuntimeError("No response from system daemon.")

    app = create_app(
        settings=RuntimeApiSettings(runtime_id="test-runtime", runtime_name="Test Runtime"),
        px4_adapter=PersistentPx4CommandAdapter(endpoint="udp://disabled", enabled=False),
        ros_executor=RuntimeRosExecutor(rclpy_module=None),
        system_adapter=_System(_Down()),
    )
    response = TestClient(app).get("/cli/system/lifecycle")
    assert response.status_code == 503 and "No response" in response.json()["detail"]

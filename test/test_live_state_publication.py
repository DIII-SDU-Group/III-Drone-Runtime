"""Every domain the GUI shows live reaches it as a WebSocket patch on change.

2026-12-04: the gripper latched a live cable and the charger drew 20 W, the
runtime's /payload/status said so, and the GUI kept showing gripper open and
0 W until a page reload: the payload domain was only ever in the connect-time
snapshot, never in a patch.
"""

import time
from types import SimpleNamespace

from fastapi.testclient import TestClient

from iii_drone_contracts import ConfigurationManifest, ConfigurationStatus
from iii_drone_runtime.api import app as app_module
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.payload import PayloadStatusCache
from iii_drone_runtime.api.px4_adapter import PersistentPx4CommandAdapter
from iii_drone_runtime.api.state_bus import RuntimeStateBus
from iii_drone_runtime.api.system_adapter import RuntimeSystemStatus
from iii_drone_runtime.ros_lifecycle import RuntimeRosExecutor


class _CaptureWebSocket:
    def __init__(self):
        self.messages = []

    async def send_json(self, message):
        self.messages.append(message)

    def patches(self, domain):
        return [
            message["payload"]["state"]
            for message in list(self.messages)
            if message["message_type"] == "patch" and message["payload"]["domain"] == domain
        ]


def _wait_for(predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError("condition was not reached before timeout")


def _live_app(capture, **kwargs):
    state_bus = RuntimeStateBus()
    state_bus.active_websocket = capture
    return create_app(
        settings=RuntimeApiSettings(runtime_id="test-runtime", runtime_name="Test Runtime"),
        state_bus=state_bus,
        px4_adapter=PersistentPx4CommandAdapter(endpoint="udp://disabled", enabled=False),
        ros_executor=RuntimeRosExecutor(rclpy_module=None),
        **kwargs,
    )


def _board(payload, *, gripper, charger, power):
    payload.handle_gripper_status(SimpleNamespace(gripper_status=gripper))
    payload.handle_charger_status(SimpleNamespace(charger_status=charger))
    payload.handle_charging_power(SimpleNamespace(data=power))
    payload.handle_battery_voltage(SimpleNamespace(data=23.9))


def test_a_gripper_and_charger_change_reaches_the_gui_as_a_payload_patch():
    payload = PayloadStatusCache()
    _board(payload, gripper=0, charger=0, power=0.0)
    capture = _CaptureWebSocket()

    with TestClient(_live_app(capture, payload_status=payload)):
        _wait_for(
            lambda: any(
                state["gripper_status"] == "open" and state["charging_power"] == 0.0
                for state in capture.patches("payload")
            )
        )
        # The cable latches; the charger starts.
        _board(payload, gripper=1, charger=1, power=20.0)
        _wait_for(
            lambda: any(
                state["gripper_status"] == "closed"
                and state["charger_status"] == "charging"
                and state["charging_power"] == 20.0
                for state in capture.patches("payload")
            )
        )


class _FailingMap:
    def __init__(self):
        self.calls = 0

    def subscribe(self, node):
        del node
        return []

    def state(self, **kwargs):
        del kwargs
        self.calls += 1
        raise RuntimeError("map source exploded")


def test_a_failing_domain_skips_only_itself_and_the_stream_keeps_going():
    payload = PayloadStatusCache()
    _board(payload, gripper=0, charger=0, power=0.0)
    capture = _CaptureWebSocket()
    failing_map = _FailingMap()

    with TestClient(_live_app(capture, payload_status=payload, map_aggregator=failing_map)):
        # The map fails every tick; the payload after it in the refresh, and
        # the refresh itself, carry on.
        _wait_for(lambda: failing_map.calls >= 3 and len(capture.patches("payload")) >= 3)
        _board(payload, gripper=1, charger=1, power=20.0)
        _wait_for(lambda: any(state["gripper_status"] == "closed" for state in capture.patches("payload")))
        assert capture.patches("vehicle") and capture.patches("mission")
    assert capture.patches("map") == []


class _SystemAdapter:
    daemon_client = SimpleNamespace()

    def __init__(self):
        self.error = None

    def status(self) -> RuntimeSystemStatus:
        return RuntimeSystemStatus(
            api_state="up",
            daemon_systemd_state="active",
            daemon_socket_state="responding",
            runtime_booted=True,
            system_active=True,
            error=self.error,
        )


def test_a_system_change_beyond_booted_and_active_reaches_the_gui():
    system = _SystemAdapter()
    capture = _CaptureWebSocket()

    with TestClient(_live_app(capture, system_adapter=system)):
        _wait_for(lambda: capture.patches("system"))
        system.error = "daemon answered slowly"
        _wait_for(
            lambda: any(
                state["degraded_reason"] == "daemon answered slowly"
                for state in capture.patches("system")
            )
        )
        # An unchanged system state is not sent again every second.
        sent = len(capture.patches("system"))
        time.sleep(1.5)
        assert len(capture.patches("system")) == sent


class _ConfigurationServer:
    def __init__(self):
        self.up = False

    def manifest(self) -> ConfigurationManifest:
        if not self.up:
            raise RuntimeError("configuration server service unavailable")
        return ConfigurationManifest(
            status=ConfigurationStatus(configuration_server_available=True, unsaved=True)
        )


def test_the_configuration_server_coming_up_reaches_the_gui(monkeypatch):
    monkeypatch.setattr(app_module, "CONFIGURATION_REFRESH_SECONDS", 0.05)
    server = _ConfigurationServer()
    capture = _CaptureWebSocket()

    with TestClient(_live_app(capture, configuration_adapter=server)):
        _wait_for(
            lambda: any(
                state["source_availability"] == "unavailable"
                for state in capture.patches("configuration")
            )
        )
        server.up = True
        _wait_for(
            lambda: any(
                state["source_availability"] == "available" and state["unsaved"] is True
                for state in capture.patches("configuration")
            )
        )
        # Its manifest's reload time alone (every 15 s) is not a change.
        sent = len(capture.patches("configuration"))
        time.sleep(0.3)
        assert len(capture.patches("configuration")) == sent


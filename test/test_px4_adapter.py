import asyncio
from dataclasses import dataclass

import sys
import time
from types import SimpleNamespace

from fastapi.testclient import TestClient
import pytest

from iii_drone_contracts import CommandId
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.px4_adapter import (
    PersistentPx4CommandAdapter,
    default_mavsdk_system_factory,
    px4_link_endpoint,
    px4_link_mavlink_endpoint,
)
from iii_drone_runtime.api.state_bus import RuntimeStateBus
from iii_drone_runtime.ros_lifecycle import RuntimeRosExecutor


@dataclass
class _ConnectionState:
    is_connected: bool


class _FakeCore:
    """mavsdk_server's connection-state stream: it reports PX4 lost and back
    on the same subscription; it ends only when the server goes away."""

    def __init__(self):
        self.disconnect = asyncio.Event()
        self.reconnect = asyncio.Event()
        self.server_gone = asyncio.Event()
        self.calls = 0
        self.closed_streams = 0

    async def connection_state(self):
        self.calls += 1
        try:
            yield _ConnectionState(True)
            await self.disconnect.wait()
            yield _ConnectionState(False)
            await self.reconnect.wait()
            yield _ConnectionState(True)
            await self.server_gone.wait()
        finally:
            self.closed_streams += 1


class _FakeTelemetry:
    def __init__(self, system):
        self.system = system

    async def armed(self):
        async for value in self._changes(lambda: self.system.armed):
            yield value

    async def flight_mode(self):
        async for value in self._changes(lambda: self.system.flight_mode):
            yield value

    async def in_air(self):
        async for value in self._changes(lambda: self.system.in_air):
            yield value

    async def health(self):
        async for value in self._changes(
            lambda: self.system.arming_checks_passed
        ):
            yield type("Health", (), {"is_armable": value})()

    async def _changes(self, value_provider):
        missing = object()
        previous = missing
        while True:
            current = value_provider()
            if current != previous:
                previous = current
                yield current
            await asyncio.sleep(0.005)


class _FakeAction:
    def __init__(self, system):
        self.system = system

    async def arm(self):
        self.system.assert_action_loop()
        self.system.commands.append("arm")
        self.system.armed = True

    async def takeoff(self):
        self.system.assert_action_loop()
        self.system.commands.append("takeoff")
        self.system.in_air = True
        self.system.flight_mode = "TAKEOFF"

    async def land(self):
        self.system.assert_action_loop()
        self.system.commands.append("land")
        self.system.in_air = False
        self.system.flight_mode = "LAND"

    async def hold(self):
        self.system.assert_action_loop()
        self.system.commands.append("hold")
        self.system.flight_mode = "HOLD"


class _FakeSystem:
    def __init__(self):
        self.core = _FakeCore()
        self.telemetry = _FakeTelemetry(self)
        self.action = _FakeAction(self)
        self.armed = False
        self.flight_mode = "POSITION"
        self.in_air = False
        self.arming_checks_passed = True
        self.commands = []
        self.closed = False
        self.expected_action_loop = None

    def assert_action_loop(self):
        if self.expected_action_loop is not None:
            assert asyncio.get_running_loop() is self.expected_action_loop

    def close(self):
        self.closed = True

    def disconnect(self):
        self.core.disconnect.set()


class _NeverConnectCore:
    async def connection_state(self):
        await asyncio.Event().wait()
        yield _ConnectionState(False)


class _NeverConnectSystem:
    def __init__(self):
        self.core = _NeverConnectCore()
        self.closed = False

    def close(self):
        self.closed = True


async def _wait_for(predicate, timeout=1.0):
    deadline = asyncio.get_running_loop().time() + timeout
    while asyncio.get_running_loop().time() < deadline:
        if predicate():
            return
        await asyncio.sleep(0.01)
    raise AssertionError("condition was not reached before timeout")


class _CaptureWebSocket:
    def __init__(self):
        self.messages = []

    async def send_json(self, message):
        self.messages.append(message)


def test_px4_adapter_connects_persistently_and_executes_commands():
    async def scenario():
        system = _FakeSystem()
        adapter = PersistentPx4CommandAdapter(
            endpoint="udp://test",
            system_factory=lambda endpoint: system,
            reconnect_backoff_seconds=0.01,
        )

        await adapter.start()
        await _wait_for(lambda: adapter.status().command_available)

        await adapter.arm()
        await adapter.takeoff()
        await adapter.hold()
        await adapter.land()

        assert system.commands == ["arm", "takeoff", "hold", "land"]
        await adapter.stop()

    asyncio.run(scenario())


def test_px4_adapter_keeps_its_one_connection_subscription_through_a_px4_link_loss():
    """mavsdk_server never drops a connection-state subscription and calls all
    of them at every new one: one per System, never one per reconnect."""

    async def scenario():
        systems = [_FakeSystem(), _FakeSystem()]
        first = systems[0]

        async def factory(endpoint):
            return systems.pop(0)

        adapter = PersistentPx4CommandAdapter(
            endpoint="udp://test",
            system_factory=factory,
            reconnect_backoff_seconds=0.01,
        )

        await adapter.start()
        await _wait_for(lambda: adapter.status().command_available)
        first.disconnect()
        await _wait_for(lambda: not adapter.status().connected)
        assert adapter.status().degraded_reason == "PX4 MAVSDK connection lost"
        with pytest.raises(RuntimeError):
            await adapter.arm()
        first.core.reconnect.set()
        await _wait_for(lambda: adapter.status().command_available)
        await adapter.arm()

        assert first.commands == ["arm"]
        assert first.closed is False and len(systems) == 1
        assert first.core.calls == 1
        assert adapter.status().reconnect_attempts == 1
        await adapter.stop()
        assert first.core.closed_streams == 1

    asyncio.run(scenario())


def test_px4_adapter_reconnects_with_a_fresh_system_when_the_server_goes_away():
    async def scenario():
        systems = [_FakeSystem(), _FakeSystem()]
        first, second = systems

        async def factory(endpoint):
            return systems.pop(0)

        adapter = PersistentPx4CommandAdapter(
            endpoint="udp://test",
            system_factory=factory,
            reconnect_backoff_seconds=0.01,
        )

        await adapter.start()
        await _wait_for(lambda: adapter.status().command_available)
        first.disconnect()
        first.core.reconnect.set()
        first.core.server_gone.set()
        await _wait_for(lambda: first.closed and len(systems) == 0 and adapter.status().command_available)

        assert adapter.status().reconnect_attempts >= 2
        assert first.core.calls == 1 and first.core.closed_streams == 1
        await adapter.arm()
        assert second.commands == ["arm"]
        await adapter.stop()

    asyncio.run(scenario())


def test_px4_adapter_bounds_never_connected_attempt_and_retries():
    async def scenario():
        systems = []
        calls = 0

        def factory(endpoint):
            nonlocal calls
            calls += 1
            system = _NeverConnectSystem()
            systems.append(system)
            return system

        adapter = PersistentPx4CommandAdapter(
            endpoint="udp://test",
            system_factory=factory,
            connection_timeout_seconds=0.03,
            reconnect_backoff_seconds=0.01,
        )
        await adapter.start()
        await _wait_for(
            lambda: calls >= 2 and all(system.closed for system in systems),
            timeout=0.5,
        )
        assert adapter.status().command_available is False
        assert adapter.status().reconnect_attempts >= 2
        assert all(system.closed for system in systems)
        assert "timed out" in (adapter.status().last_error or "")
        await adapter.stop()

    asyncio.run(scenario())


def test_px4_adapter_recovers_with_fresh_system_after_bounded_attempt_timeout():
    async def scenario():
        stale_system = _NeverConnectSystem()
        healthy_system = _FakeSystem()
        systems = [stale_system, healthy_system]

        def factory(endpoint):
            return systems.pop(0)

        adapter = PersistentPx4CommandAdapter(
            endpoint="udp://test",
            system_factory=factory,
            connection_timeout_seconds=0.03,
            reconnect_backoff_seconds=0.01,
        )
        await adapter.start()
        await _wait_for(lambda: adapter.status().command_available)
        assert stale_system.closed is True
        assert healthy_system.commands == []
        await adapter.arm()
        assert healthy_system.commands == ["arm"]
        await adapter.stop()

    asyncio.run(scenario())


def test_default_factory_connects_to_the_shared_px4_link_without_starting_a_server(monkeypatch):
    created = []

    class SharedServerSystem(_FakeSystem):
        def __init__(self, **kwargs):
            super().__init__()
            self.kwargs = kwargs
            self.connect_kwargs = None
            created.append(self)

        async def connect(self, **kwargs):
            self.connect_kwargs = kwargs

        def _start_mavsdk_server(self, *args, **kwargs):
            raise AssertionError("the Runtime API must never start its own mavsdk_server")

    monkeypatch.setitem(sys.modules, "mavsdk", SimpleNamespace(System=SharedServerSystem))

    system = asyncio.run(default_mavsdk_system_factory("127.0.0.1:50051"))

    assert created == [system]
    assert system.kwargs == {"mavsdk_server_address": "127.0.0.1", "port": 50051}
    # No MAVLink address: connect() only opens the gRPC channel to the server.
    assert system.connect_kwargs == {}


def test_px4_link_endpoint_follows_the_grpc_port_environment(monkeypatch):
    monkeypatch.delenv("III_PX4_LINK_GRPC_PORT", raising=False)
    assert px4_link_endpoint() == "127.0.0.1:50051"
    assert PersistentPx4CommandAdapter(enabled=False).endpoint == "127.0.0.1:50051"
    monkeypatch.setenv("III_PX4_LINK_GRPC_PORT", "50061")
    assert px4_link_endpoint() == "127.0.0.1:50061"
    assert PersistentPx4CommandAdapter(enabled=False).status().endpoint == "127.0.0.1:50061"
    monkeypatch.setenv("III_PX4_LINK_GRPC_PORT", "not-a-port")
    with pytest.raises(ValueError):
        px4_link_endpoint()


def test_adapter_reconnects_to_the_shared_server_with_a_fresh_system(monkeypatch):
    async def scenario():
        started = asyncio.Event()
        addresses = []

        class SharedServerSystem(_FakeSystem):
            def __init__(self, *, block_connect, **kwargs):
                super().__init__()
                addresses.append(kwargs)
                self.block_connect = block_connect

            async def connect(self, **_kwargs):
                if self.block_connect:
                    started.set()
                    await asyncio.Event().wait()

        blocks = [True, False]
        monkeypatch.setitem(
            sys.modules,
            "mavsdk",
            SimpleNamespace(System=lambda **kwargs: SharedServerSystem(block_connect=blocks.pop(0), **kwargs)),
        )
        adapter = PersistentPx4CommandAdapter(
            endpoint="127.0.0.1:50051",
            system_factory=default_mavsdk_system_factory,
            connection_timeout_seconds=0.05,
            reconnect_backoff_seconds=0.01,
        )
        try:
            await adapter.start()
            await asyncio.wait_for(started.wait(), timeout=1.0)
            await _wait_for(lambda: adapter.status().command_available, timeout=1.0)
            assert adapter.status().reconnect_attempts >= 2
            assert addresses == [{"mavsdk_server_address": "127.0.0.1", "port": 50051}] * 2
            await adapter.arm()
        finally:
            await adapter.stop()

    asyncio.run(scenario())


def test_status_reports_the_px4_links_mavlink_endpoint(monkeypatch):
    for name in ("III_PX4_LINK_ENDPOINT", "III_RUNTIME_API_PX4_MAVLINK_ENDPOINT"):
        monkeypatch.delenv(name, raising=False)
    assert px4_link_mavlink_endpoint() == "udpin://0.0.0.0:14540"
    monkeypatch.setenv("III_RUNTIME_API_PX4_MAVLINK_ENDPOINT", "udpin://0.0.0.0:14542")
    assert px4_link_mavlink_endpoint() == "udpin://0.0.0.0:14542"
    monkeypatch.setenv("III_PX4_LINK_ENDPOINT", "udpin://0.0.0.0:14544")
    status = PersistentPx4CommandAdapter(enabled=False).status()
    assert status.mavlink_endpoint == "udpin://0.0.0.0:14544"
    assert status.as_dict()["mavlink_endpoint"] == "udpin://0.0.0.0:14544"
    assert status.as_dict()["endpoint"] == px4_link_endpoint()


def test_px4_adapter_reports_degraded_when_mavlink_unavailable():
    async def failing_factory(endpoint):
        raise RuntimeError("no MAVLink heartbeat")

    async def scenario():
        adapter = PersistentPx4CommandAdapter(
            endpoint="udp://missing",
            system_factory=failing_factory,
            reconnect_backoff_seconds=0.01,
        )

        await adapter.start()
        await _wait_for(lambda: adapter.status().last_error == "no MAVLink heartbeat")

        status = adapter.status()
        assert status.command_available is False
        assert status.source_availability == "degraded"
        assert status.degraded_reason == "PX4 MAVSDK command transport unavailable"
        await adapter.stop()

    asyncio.run(scenario())


def test_px4_adapter_sync_dispatch_runs_on_adapter_loop_from_other_thread():
    async def scenario():
        system = _FakeSystem()
        adapter = PersistentPx4CommandAdapter(
            endpoint="udp://test",
            system_factory=lambda endpoint: system,
            reconnect_backoff_seconds=0.01,
        )

        await adapter.start()
        await _wait_for(lambda: adapter.status().command_available)
        system.expected_action_loop = asyncio.get_running_loop()
        result_holder = {}

        def dispatch():
            result_holder["telemetry"] = adapter.run_blocking(lambda px4: px4.arm())

        await asyncio.wait_for(asyncio.to_thread(dispatch), timeout=1.0)

        assert system.commands == ["arm"]
        assert result_holder["telemetry"].armed is not None
        await adapter.stop()

    asyncio.run(scenario())


def test_runtime_api_exposes_px4_status_and_px4_command_dispatch():
    system = _FakeSystem()
    adapter = PersistentPx4CommandAdapter(
        endpoint="udp://test",
        system_factory=lambda endpoint: system,
        reconnect_backoff_seconds=0.01,
    )
    app = create_app(
        settings=RuntimeApiSettings(
            runtime_id="test-runtime",
            runtime_name="Test Runtime",
        ),
        px4_adapter=adapter,
    )

    with TestClient(app) as client:
        token = client.post("/session/login", json={}).json()["session_token"]
        headers = {"Authorization": f"Bearer {token}"}

        status = client.get("/px4/status", headers=headers)
        command = client.post(
            "/commands/actions/start",
            headers=headers,
            json={"request_id": "px4-1", "command_id": CommandId.PX4_HOLD.value},
        )

    assert status.status_code == 200
    assert status.json()["latest"]["command_transport"]["command_available"] is True
    assert command.status_code == 200
    assert command.json()["accepted"] is True
    assert system.commands == ["hold"]


def test_runtime_api_returns_px4_command_without_waiting_for_domain_refresh(monkeypatch):
    system = _FakeSystem()
    adapter = PersistentPx4CommandAdapter(
        endpoint="udp://test",
        system_factory=lambda endpoint: system,
        reconnect_backoff_seconds=0.01,
    )
    app = create_app(
        settings=RuntimeApiSettings(
            runtime_id="test-runtime",
            runtime_name="Test Runtime",
        ),
        px4_adapter=adapter,
    )

    # This is the expensive reconciliation path that used to execute inline
    # after every accepted command.
    monkeypatch.setattr(
        "iii_drone_runtime.api.app.RuntimeMapAggregator.state",
        lambda self, force=False: (time.sleep(0.25), self._state)[1],
    )

    with TestClient(app) as client:
        token = client.post("/session/login", json={}).json()["session_token"]
        started_at = time.monotonic()
        response = client.post(
            "/commands/actions/start",
            headers={"Authorization": f"Bearer {token}"},
            json={"request_id": "px4-fast-arm", "command_id": CommandId.PX4_ARM.value},
        )
        elapsed = time.monotonic() - started_at

    assert response.json()["accepted"] is True
    assert elapsed < 0.2


def test_px4_commands_do_not_wait_for_fresh_telemetry_subscriptions():
    async def scenario():
        system = _FakeSystem()
        adapter = PersistentPx4CommandAdapter(
            endpoint="udp://test",
            system_factory=lambda endpoint: system,
            reconnect_backoff_seconds=0.01,
        )

        await adapter.start()
        await _wait_for(lambda: adapter.status().command_available)

        async def blocked_snapshot():
            await asyncio.Event().wait()

        adapter.telemetry_snapshot = blocked_snapshot
        await asyncio.wait_for(adapter.arm(), timeout=0.1)
        await asyncio.wait_for(adapter.takeoff(), timeout=0.1)

        assert system.commands == ["arm", "takeoff"]
        await adapter.stop()

    asyncio.run(scenario())


def test_runtime_api_publishes_vehicle_and_control_patches_after_px4_command():
    system = _FakeSystem()
    adapter = PersistentPx4CommandAdapter(
        endpoint="udp://test",
        system_factory=lambda endpoint: system,
        reconnect_backoff_seconds=0.01,
    )
    state_bus = RuntimeStateBus()
    capture = _CaptureWebSocket()
    state_bus.active_websocket = capture
    app = create_app(
        settings=RuntimeApiSettings(
            runtime_id="test-runtime",
            runtime_name="Test Runtime",
        ),
        px4_adapter=adapter,
        state_bus=state_bus,
        ros_executor=RuntimeRosExecutor(rclpy_module=None),
    )

    with TestClient(app) as client:
        token = client.post("/session/login", json={}).json()["session_token"]
        headers = {"Authorization": f"Bearer {token}"}
        command = client.post(
            "/commands/actions/start",
            headers=headers,
            json={"request_id": "px4-arm-1", "command_id": CommandId.PX4_ARM.value},
        )
        assert command.status_code == 200
        assert command.json()["accepted"] is True

        async def patches_published():
            await _wait_for(
                lambda: any(
                    message["message_type"] == "patch"
                    and message["payload"]["domain"] == "vehicle"
                    and message["payload"]["state"]["armed"] is True
                    for message in capture.messages
                )
                and any(
                    message["message_type"] == "patch" and message["payload"]["domain"] == "control"
                    for message in capture.messages
                ),
                timeout=10.0,
            )

        asyncio.run(patches_published())

    vehicle_patch = next(
        message for message in capture.messages
        if message["message_type"] == "patch"
        and message["payload"]["domain"] == "vehicle"
        and message["payload"]["state"]["armed"] is True
    )
    control_patch = next(
        message
        for message in capture.messages
        if message["message_type"] == "patch"
        and message["payload"]["domain"] == "control"
        and message["payload"]["state"]["latest"]["command_permissions"][CommandId.PX4_TAKEOFF.value] == []
    )
    assert vehicle_patch["payload"]["state"]["armed"] is True
    assert control_patch["payload"]["state"]["latest"]["command_permissions"][CommandId.PX4_TAKEOFF.value] == []


def test_runtime_api_px4_command_rejects_with_frontend_visible_reason_when_unavailable():
    adapter = PersistentPx4CommandAdapter(endpoint="udp://disabled", enabled=False)
    app = create_app(
        settings=RuntimeApiSettings(
            runtime_id="test-runtime",
            runtime_name="Test Runtime",
        ),
        px4_adapter=adapter,
    )

    with TestClient(app) as client:
        token = client.post("/session/login", json={}).json()["session_token"]
        headers = {"Authorization": f"Bearer {token}"}
        command = client.post(
            "/commands/actions/start",
            headers=headers,
            json={"request_id": "px4-2", "command_id": CommandId.PX4_ARM.value},
        )

    payload = command.json()
    assert payload["accepted"] is False
    assert payload["rejection"]["code"] == "degraded_state"
    assert "disabled by configuration" in payload["rejection"]["message"]
    assert payload["result"]["transport"]["command_available"] is False

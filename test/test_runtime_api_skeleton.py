from types import SimpleNamespace

from fastapi.testclient import TestClient

from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.mission_status import MissionStatusCache
from iii_drone_runtime.api.px4_state import FusedPx4StateProvider
from iii_drone_runtime.api.system_adapter import RuntimeSystemStatus
from iii_drone_runtime.api.flight_data import FlightTree
from iii_drone_runtime.api.flight_data_monitor import FlightDataMonitor
from test_px4_state import _FakeCommandAdapter, _command_status
from flight_data_fakes import DaemonFlightData, blocking_px4_log, daemon_flight_data, flight_data_monitor


def _client() -> TestClient:
    app = create_app(
        RuntimeApiSettings(
            runtime_id="test-runtime",
            runtime_name="Test Runtime",
            profile="sim",
        )
    )
    return TestClient(app)


class _MutableSystemAdapter:
    daemon_client = SimpleNamespace()

    def __init__(self, *, booted: bool, active: bool):
        self.booted = booted
        self.active = active

    def status(self) -> RuntimeSystemStatus:
        return RuntimeSystemStatus(
            api_state="up",
            daemon_systemd_state="active",
            daemon_socket_state="responding",
            runtime_booted=self.booted,
            system_active=self.active,
        )


def _mission_status_message() -> SimpleNamespace:
    return SimpleNamespace(
        active_catalog_id="inspection-production",
        catalog_hash="sha256:" + "a" * 64,
        active_entry_hash="sha256:" + "b" * 64,
        catalog_ready=True,
        mission_active=False,
        mission_state_label="ready",
        required_modes=["executor"],
        registered_modes=["executor"],
        owned_mode="executor",
        modes=[
            SimpleNamespace(
                mode_key="executor",
                display_name="Inspection Demo",
                mode_id=77,
                mode_id_valid=True,
                registered=True,
                active=False,
                tree_running=False,
                tree_finished=False,
            )
        ],
        required_modes_registered=True,
    )


def test_identity_is_minimal_and_unauthenticated():
    response = _client().get("/identity")

    assert response.status_code == 200
    payload = response.json()
    assert payload["runtime_id"] == "test-runtime"
    assert payload["runtime_name"] == "Test Runtime"
    assert "system" not in payload
    assert "vehicle" not in payload


def test_developer_endpoints_accept_requests_without_credentials():
    client = _client()

    assert client.get("/session").status_code == 200
    assert client.post("/commands/actions/start", json={"request_id": "r", "command_id": "px4.hold"}).status_code == 200
    assert client.get("/cli/readiness").status_code == 200

    response = client.get("/session", headers={"Authorization": "Bearer wrong"})
    assert response.status_code == 200


def test_detailed_state_and_logs_are_available_to_the_developer():
    client = _client()

    protected_reads = [
        "/runtime/status",
        "/system/health",
        "/subsystems/health",
        "/mission/status",
        "/operations/status",
        "/payload/status",
        "/perception/status",
        "/powerline/status",
        "/flight-data/status",
        "/flight-data/flights",
        "/configuration/status",
        "/vehicle/status",
        "/control/status",
        "/map/state",
        "/events/recent",
        "/logs/sources",
        "/logs/runtime_api/tail",
    ]

    assert client.get("/identity").status_code == 200
    assert client.get("/health").status_code == 200
    for path in protected_reads:
        assert client.get(path).status_code == 200, path


def test_login_and_auth_gated_stub_routes():
    client = _client()

    login = client.post("/session/login", json={"client_label": "pytest"})
    assert login.status_code == 200
    token = login.json()["session_token"]
    headers = {"Authorization": f"Bearer {token}"}

    assert client.get("/session", headers=headers).status_code == 200
    action = client.post(
        "/commands/actions/start",
        headers=headers,
        json={"request_id": "req-1", "command_id": "px4.hold"},
    )
    assert action.status_code == 200
    assert action.json()["accepted"] is False

    service = client.post(
        "/commands/services/call",
        headers=headers,
        json={"request_id": "req-2", "service_type": "logs", "service_name": "logs.list_sources"},
    )
    assert service.status_code == 200
    assert service.json()["ok"] is False


def test_cli_endpoints_and_openapi_schema(monkeypatch, tmp_path):
    # No daemon here, even on a host whose system daemon runs.
    monkeypatch.setenv("III_SYSTEM_DAEMON_SOCKET", str(tmp_path / "no-daemon.sock"))
    client = _client()

    readiness = client.get("/cli/readiness")
    assert readiness.status_code == 200
    assert readiness.json()["accepted"] is True

    vehicle = client.get("/cli/vehicle/status")
    assert vehicle.status_code == 200
    assert vehicle.json()["armed"] is None

    # No daemon here: the CLI's flight data gate learns why.
    flight_data = client.get("/cli/flight-data/status")
    assert flight_data.status_code == 200
    assert flight_data.json()["available"] is False
    assert flight_data.json()["error"]

    openapi = client.get("/openapi.json")
    assert openapi.status_code == 200
    schemas = openapi.json()["components"]["schemas"]
    assert "ApiIdentity" in schemas
    assert "CommandRequest" in schemas
    assert "ActionStartResponse" in schemas


def test_websocket_sends_initial_snapshot_without_a_token():
    client = _client()

    with client.websocket_connect("/ws") as websocket:
        message = websocket.receive_json()

    assert message["message_type"] == "snapshot"
    assert message["message_id"] == "initial-snapshot"
    assert "system" in message["payload"]


def test_websocket_initial_snapshot_hydrates_live_vehicle_and_control_state():
    app = create_app(
        RuntimeApiSettings(
            runtime_id="test-runtime",
            runtime_name="Test Runtime",
            profile="sim",
        ),
        px4_state_provider=FusedPx4StateProvider(command_adapter=_FakeCommandAdapter(_command_status())),
    )
    client = TestClient(app)
    token = client.post("/session/login", json={}).json()["session_token"]

    with client.websocket_connect(f"/ws?token={token}") as websocket:
        message = websocket.receive_json()

    payload = message["payload"]
    assert payload["vehicle"]["armed"] is True
    assert payload["vehicle"]["in_air"] is True
    assert payload["vehicle"]["nav_state"] == "hold"
    assert payload["control"]["latest"]["command_permissions"]["px4.arm"] == []


def test_mission_status_reconciles_system_running_from_live_adapter_without_health_read():
    system_adapter = _MutableSystemAdapter(booted=False, active=False)
    mission_status = MissionStatusCache()
    mission_status.handle_message(_mission_status_message())
    client = TestClient(
        create_app(
            RuntimeApiSettings(
                runtime_id="test-runtime",
                runtime_name="Test Runtime",
                profile="sim",
            ),
            system_adapter=system_adapter,
            mission_status=mission_status,
        )
    )

    stopped = client.get("/mission/status")
    assert "system is not running" in stopped.json()["latest"]["activation_rejections"]

    system_adapter.booted = True
    system_adapter.active = True
    running = client.get("/mission/status")
    assert "system is not running" not in running.json()["latest"]["activation_rejections"]

    system_adapter.active = False
    stopped_again = client.get("/mission/status")
    assert "system is not running" in stopped_again.json()["latest"]["activation_rejections"]


class _CountingFlightDataMonitor(FlightDataMonitor):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.status_reads = 0

    def status(self, **kwargs):
        # The mission preflight's reads (the only ones with a max age).
        if "max_age_seconds" in kwargs:
            self.status_reads += 1
        return super().status(**kwargs)


def test_state_refresh_builds_the_mission_state_once():
    flight_data = _CountingFlightDataMonitor(
        status_reader=DaemonFlightData(daemon_flight_data(profile="sim")),
        tree=FlightTree(root="/nonexistent", profile="sim"),
    )
    client = TestClient(
        create_app(
            RuntimeApiSettings(
                runtime_id="test-runtime",
                runtime_name="Test Runtime",
                profile="sim",
            ),
            flight_data_monitor=flight_data,
        )
    )

    with client.websocket_connect("/ws") as websocket:
        websocket.receive_json()
    # Every permission gate shares the refresh's one mission state: one
    # flight data read for its preflight.
    assert flight_data.status_reads == 1

    client.get("/mission/status")
    client.get("/mission/status")
    # Reads outside a refresh still build their own state.
    assert flight_data.status_reads == 3


def test_cli_flight_data_status_is_the_daemons_object_as_is():
    reader = DaemonFlightData(daemon_flight_data(profile="opti_track", a_newer_field={"x": 1}))
    client = TestClient(
        create_app(
            RuntimeApiSettings(runtime_id="test-runtime", runtime_name="Test Runtime", profile="opti_track"),
            flight_data_monitor=flight_data_monitor(reader=reader),
        )
    )

    payload = client.get("/cli/flight-data/status").json()
    assert payload == reader.status
    assert payload["px4_log"]["blocking"] is False

    reader.status["px4_log"] = blocking_px4_log()
    assert client.get("/cli/flight-data/status").json()["px4_log"]["blocking"] is True

    reader.error = "No response from system daemon."
    assert client.get("/cli/flight-data/status").json() == {
        "available": False,
        "error": "No response from system daemon.",
    }
    schema = client.get("/openapi.json").json()
    assert "/cli/flight-data/status" in schema["paths"]
    assert "/flight-data/flights/{flight_id}/timeline" in schema["paths"]
    assert "/rosbag/status" not in schema["paths"] and "/rosbags" not in schema["paths"]


def test_cli_flight_data_px4_download_forwards_to_the_daemon():
    monitor = flight_data_monitor(reader=DaemonFlightData(daemon_flight_data(profile="opti_track")))
    calls = []
    monitor._requester = lambda flights, all_flights: calls.append((flights, all_flights)) or {
        "ok": True, "result": {"request": {"id": "1", "flights": flights, "state": "queued"}}}
    client = TestClient(
        create_app(
            RuntimeApiSettings(runtime_id="test-runtime", runtime_name="Test Runtime", profile="opti_track"),
            flight_data_monitor=monitor,
        )
    )
    reply = client.post("/cli/flight-data/px4-download", json={"flights": ["2026-12-02_14-02-10Z"]}).json()
    assert reply["ok"] is True and reply["result"]["request"]["state"] == "queued"
    assert client.post("/cli/flight-data/px4-download", json={"all": True}).json()["ok"] is True
    assert calls == [(["2026-12-02_14-02-10Z"], False), ([], True)]
    assert client.post("/cli/flight-data/px4-download", json={"flights": ["../etc"]}).status_code == 400


def test_cli_flight_data_cut_forwards_to_the_daemon_and_the_gui_command_too():
    monitor = flight_data_monitor(reader=DaemonFlightData(daemon_flight_data(profile="real")))
    calls = []

    def cut(note):
        calls.append(note)
        if note == "armed":
            return {"ok": False, "code": "FLIGHT_CUT_REFUSED", "error": "the aircraft is armed: disarm first"}
        return {"ok": True, "result": {"closed": "2026-12-14_10-00-00Z", "opened": "2026-12-14_10-30-00Z"}}

    monitor._cut_requester = cut
    client = TestClient(
        create_app(
            RuntimeApiSettings(runtime_id="test-runtime", runtime_name="Test Runtime", profile="real"),
            flight_data_monitor=monitor,
        )
    )
    reply = client.post("/cli/flight-data/cut", json={"note": "battery swap"}).json()
    assert reply == {"ok": True, "result": {"closed": "2026-12-14_10-00-00Z", "opened": "2026-12-14_10-30-00Z"}}
    refused = client.post("/cli/flight-data/cut", json={"note": "armed"}).json()
    assert refused == {"ok": False, "code": "FLIGHT_CUT_REFUSED", "error": "the aircraft is armed: disarm first"}
    assert client.post("/cli/flight-data/cut", json={"note": 5}).status_code == 400
    assert client.post("/cli/flight-data/cut").json()["ok"] is True
    assert calls == ["battery swap", "armed", None]
    assert "/cli/flight-data/cut" in client.get("/openapi.json").json()["paths"]


def test_cli_flight_data_px4_download_names_px4_logs_or_only_lists():
    monitor = flight_data_monitor(reader=DaemonFlightData(daemon_flight_data(profile="real")))
    calls = []

    def requester(flights, all_flights, **options):
        calls.append((flights, all_flights, options))
        if options.get("px4_logs") == [{"kind": "latest"}]:
            return {"ok": False, "code": "PX4_LOG_ARMING_CHECK_NOT_RUNNING",
                    "error": "III's PX4 arming check has not answered PX4 since the system daemon started"}
        return {"ok": True, "result": {"request": {"id": "1", "flights": flights, "state": "queued"}}}

    monitor._requester = requester
    client = TestClient(
        create_app(
            RuntimeApiSettings(runtime_id="test-runtime", runtime_name="Test Runtime", profile="real"),
            flight_data_monitor=monitor,
        )
    )
    selectors = [{"kind": "latest_flown"}, {"kind": "id", "id": 12},
                 {"kind": "time", "time": "2026-12-04T14:06:04Z", "tolerance_seconds": 60}]
    assert client.post("/cli/flight-data/px4-download", json={"px4_logs": selectors}).json()["ok"] is True
    assert client.post("/cli/flight-data/px4-download", json={"list": True}).json()["ok"] is True
    refused = client.post("/cli/flight-data/px4-download", json={"px4_logs": [{"kind": "latest"}]}).json()
    assert refused["code"] == "PX4_LOG_ARMING_CHECK_NOT_RUNNING"
    assert calls == [([], False, {"px4_logs": selectors}), ([], False, {"list_logs": True}),
                     ([], False, {"px4_logs": [{"kind": "latest"}]})]
    for bad in ({"px4_logs": "latest"}, {"px4_logs": [{"kind": "oldest"}]}, {"px4_logs": ["latest"]},
                {"px4_logs": [{"kind": "latest"}] * 17}):
        assert client.post("/cli/flight-data/px4-download", json=bad).status_code == 400
    assert len(calls) == 3

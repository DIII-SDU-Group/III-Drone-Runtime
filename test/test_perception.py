from datetime import datetime, timedelta, timezone
from types import SimpleNamespace
from threading import Lock, Thread
import time

from fastapi.testclient import TestClient

from iii_drone_contracts import CommandId, VehicleDomainState
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.mission_status import MissionStatusCache
from iii_drone_runtime.api.operation_status import CustomOperationStatusCache
from iii_drone_runtime.api.perception import PerceptionStatusCache, RosPowerlineOverviewServiceAdapter
from iii_drone_runtime.api.map_state import RuntimeMapAggregator

from flight_data_fakes import FLIGHT_ID, flight_data_monitor


class _FakePLMapperService:
    def __init__(self):
        self.commands = []

    def command(self, command, *, reset=False):
        self.commands.append((command, reset))
        return {"success": True, "command": command, "reset": reset}


class _FakeOverviewService:
    def __init__(self):
        self.requests = []
        self.flight_ids = []
        self.clear_count = 0

    def update(self, *, timeout_s, flight_id=""):
        self.requests.append(timeout_s)
        self.flight_ids.append(flight_id)
        return {"success": True, "timeout_s": timeout_s}

    def clear(self):
        self.clear_count += 1
        return {"success": True, "message": "powerline overview cleared"}


class _FakePylonService:
    def __init__(self):
        self.captures = []
        self.clear_count = 0

    def capture_current(self, *, pylon_id, replace_existing, flight_id=""):
        self.captures.append((pylon_id, replace_existing))
        return {
            "success": True,
            "captured_pylon": {"id": pylon_id, "x": 1.0, "y": 2.0},
            "stored_pylon_overview": {"frame_id": "world", "pylons": []},
            "persistence_source": "operator_capture_gnss",
        }

    def clear(self):
        self.clear_count += 1
        return {"success": True, "stored_pylon_overview": {"frame_id": "world", "pylons": []}}


def test_ros_service_adapter_waits_for_existing_executor_without_spinning_node():
    class _Request:
        timeout_s = 0

    class _Service:
        Request = _Request

    class _Future:
        # Like an rclpy Future: a callback added after completion runs at once.
        # (The completing thread can win the race against add_done_callback on
        # a loaded host; the old fake then called None.)
        def __init__(self):
            self._lock = Lock()
            self._done = False
            self._callbacks = []

        def add_done_callback(self, callback):
            with self._lock:
                if not self._done:
                    self._callbacks.append(callback)
                    return
            callback(self)

        def set_done(self):
            with self._lock:
                self._done = True
                callbacks, self._callbacks = self._callbacks, []
            for callback in callbacks:
                callback(self)

        def result(self):
            return "stored"

    future = _Future()

    class _Client:
        def wait_for_service(self, *, timeout_sec):
            return True

        def call_async(self, request):
            assert request.timeout_s == 5

            def complete():
                time.sleep(0.01)
                future.set_done()

            Thread(target=complete).start()
            return future

    class _Node:
        def create_client(self, service_type, service_name):
            assert service_type is _Service
            assert service_name == "/overview"
            return _Client()

    adapter = RosPowerlineOverviewServiceAdapter(node_provider=lambda: _Node())

    assert adapter._call(_Service, "/overview", timeout_sec=5.0, timeout_s=5) == "stored"


class _VehicleStateProvider:
    def __init__(self, *, nav_state="hold"):
        self._state = VehicleDomainState(
            source_label="px4_fusion",
            freshness="fresh",
            source_availability="available",
            armed=True,
            in_air=True,
            nav_state=nav_state,
        )

    def state(self):
        return self._state

    def dangerous_command_rejection_reason(self):
        return None


def _mission_cache(*, active=False):
    cache = MissionStatusCache()
    cache.handle_message(
        SimpleNamespace(
            active_catalog_id="inspection-production",
            catalog_hash="sha256:" + "a" * 64,
            active_entry_hash="sha256:" + "b" * 64,
            default_catalog_id="inspection-production",
            configuration_profile="sim",
            classification="production",
            compatible_profiles=["real", "opti_track", "sim"],
            temporary_override=False,
            experimental=False,
            experimental_warning="",
            catalog_ready=True,
            catalog_error="",
            mission_active=active,
            mission_state_label="active" if active else "ready",
            required_modes=["mission"],
            registered_modes=["mission"],
            owned_mode="Mission",
            control_owner="mission" if active else "",
            ready=True,
            degraded=False,
            degraded_reasons=[],
            required_modes_registered=True,
        )
    )
    return cache


def _operation_cache(*, active=False):
    cache = CustomOperationStatusCache()
    cache.handle_message(
        SimpleNamespace(
            operation_state_label="active" if active else "ready",
            operation_active=active,
            active_operation="hover" if active else "",
            custom_operation_modes_registered=True,
            required_modes=["CustomOperation"],
            registered_modes=["CustomOperation"],
            owned_mode="CustomOperation",
            control_owner="custom_operation" if active else "",
            cancel_available=active,
            degraded=False,
            degraded_reasons=[],
        )
    )
    return cache


def _perception_status():
    cache = PerceptionStatusCache()
    cache.handle_pl_mapper_state(SimpleNamespace(data="running"))
    cache.handle_pl_direction_status(SimpleNamespace(data="healthy"))
    cache.handle_hough_status(SimpleNamespace(data="ready"))
    cache.handle_stored_overview_status(SimpleNamespace(data="Powerline stored"))
    cache.handle_stored_pylon_status(SimpleNamespace(data="Pylon overview stored"))
    cache.handle_live_powerline(SimpleNamespace(lines=[object(), object(), object(), object()]))
    return cache


def _client(*, mission_active=False, operation_active=False, perception_status=None, pl_service=None, overview_service=None, pylon_service=None, px4_state_provider=None, flight_data=None, map_aggregator=None):
    return TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="test-runtime",
                runtime_name="Test Runtime",
            ),
            mission_status=_mission_cache(active=mission_active),
            operation_status=_operation_cache(active=operation_active),
            perception_status=perception_status or _perception_status(),
            pl_mapper_service=pl_service or _FakePLMapperService(),
            powerline_overview_service=overview_service or _FakeOverviewService(),
            pylon_overview_service=pylon_service or _FakePylonService(),
            px4_state_provider=px4_state_provider,
            flight_data_monitor=flight_data or flight_data_monitor(),
            map_aggregator=map_aggregator,
        )
    )


def _headers(client):
    token = client.post("/session/login", json={}).json()["session_token"]
    return {"Authorization": f"Bearer {token}"}


def test_perception_and_powerline_status_include_current_gui_fields():
    client = _client()
    headers = _headers(client)

    perception = client.get("/perception/status", headers=headers)
    powerline = client.get("/powerline/status", headers=headers)

    assert perception.status_code == 200
    assert perception.json()["pl_mapper_state"] == "running"
    assert perception.json()["pl_direction_status"] == "healthy"
    assert perception.json()["hough_status"] == "ready"
    assert perception.json()["latest"]["permissions"]["mutating_commands_allowed"] is True
    assert powerline.json()["stored_overview_status"] == "Powerline stored"
    assert powerline.json()["latest"]["stored_pylon_status"] == "Pylon overview stored"
    assert powerline.json()["latest"]["mission_overview_rejections"] == []
    assert powerline.json()["live_perception_status"] == "available"
    assert powerline.json()["latest"]["live_powerline_line_count"] == 4
    assert powerline.json()["latest"]["live_powerline_publisher_available"] is True
    assert powerline.json()["latest"]["last_live_powerline_sample_at"] is not None


def test_mission_overview_rejections_identify_missing_invalid_and_stale_inputs():
    now = datetime.now(timezone.utc)
    cache = PerceptionStatusCache(overview_stale_after_seconds=3.0)

    assert cache.mission_overview_rejections(now=now) == [
        "stored powerline overview status has not been received",
        "stored pylon overview status has not been received",
    ]

    cache.handle_stored_overview_status(SimpleNamespace(data="No powerline stored"))
    cache.handle_stored_pylon_status(SimpleNamespace(data="No valid pylon overview stored"))
    assert cache.mission_overview_rejections() == [
        "No powerline stored",
        "No valid pylon overview stored",
    ]

    cache.handle_stored_overview_status(SimpleNamespace(data="Powerline stored on disk (GNSS)"))
    cache.handle_stored_pylon_status(SimpleNamespace(data="Pylon overview stored on disk (GNSS)"))
    assert cache.mission_overview_rejections() == []

    stale_time = datetime.now(timezone.utc) + timedelta(seconds=4)
    assert cache.mission_overview_rejections(now=stale_time) == [
        "stored powerline overview status is stale",
        "stored pylon overview status is stale",
    ]


def test_powerline_status_timestamp_refreshes_while_live_topic_publisher_exists():
    cache = PerceptionStatusCache()
    cache.handle_live_powerline(SimpleNamespace(lines=[object(), object()]))
    old_timestamp = datetime.now(timezone.utc) - timedelta(seconds=60)
    cache._last_powerline_update_at = old_timestamp

    class _Node:
        def count_publishers(self, topic):
            assert topic == "/perception/pl_mapper/powerline"
            return 1

    cache.refresh_graph_state(_Node())
    state = cache.powerline_state()

    assert state.source_timestamp > old_timestamp
    assert state.latest["live_powerline_line_count"] == 2
    assert state.latest["live_powerline_publisher_available"] is True


def test_powerline_status_timestamp_refreshes_each_state_read_when_live_topic_is_running():
    cache = PerceptionStatusCache()
    cache.handle_live_powerline(SimpleNamespace(lines=[object(), object()]))
    old_timestamp = datetime.now(timezone.utc) - timedelta(seconds=60)
    cache._last_powerline_update_at = old_timestamp
    cache._live_powerline_publisher_available = True

    state = cache.powerline_state()

    assert state.source_timestamp > old_timestamp
    assert state.latest["last_live_powerline_sample_at"] is not None


def test_pl_mapper_commands_use_typed_service_adapter():
    pl_service = _FakePLMapperService()
    client = _client(pl_service=pl_service)
    headers = _headers(client)

    response = client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": "pl-start",
            "command_id": CommandId.PERCEPTION_PL_MAPPER_START.value,
            "parameters": {"reset": True},
        },
    )
    freeze = client.post(
        "/commands/actions/start",
        headers=headers,
        json={"request_id": "pl-freeze", "command_id": CommandId.PERCEPTION_PL_MAPPER_FREEZE.value},
    )

    assert response.json()["accepted"] is True
    assert freeze.json()["accepted"] is True
    assert pl_service.commands == [("start", True), ("freeze", False)]


def test_powerline_overview_update_uses_typed_service_adapter():
    overview_service = _FakeOverviewService()
    pl_service = _FakePLMapperService()
    client = _client(overview_service=overview_service, pl_service=pl_service)
    headers = _headers(client)

    response = client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": "overview-update",
            "command_id": CommandId.POWERLINE_OVERVIEW_UPDATE.value,
            "parameters": {"timeout_s": 7},
        },
    )

    assert response.json()["accepted"] is True
    assert overview_service.requests == [7]
    # Storing the overview only stores it: no freeze and no stop (user
    # decision 2026-12-11); the mapper keeps its state.
    assert pl_service.commands == []


def test_storing_overviews_never_commands_the_pl_mapper():
    # Neither a stored powerline overview, a refused one, nor a pylon capture
    # changes the PL mapper's state.
    pl_service = _FakePLMapperService()
    pylon_service = _FakePylonService()

    class _RefusingOverviewService(_FakeOverviewService):
        def update(self, *, timeout_s, flight_id=""):
            super().update(timeout_s=timeout_s, flight_id=flight_id)
            return {"success": False, "message": "no fresh measured powerline sample"}

    for overview_service in (_FakeOverviewService(), _RefusingOverviewService()):
        client = _client(overview_service=overview_service, pl_service=pl_service, pylon_service=pylon_service)
        headers = _headers(client)
        client.post(
            "/commands/actions/start",
            headers=headers,
            json={"request_id": "overview-store", "command_id": CommandId.POWERLINE_OVERVIEW_UPDATE.value},
        )
        client.post(
            "/commands/actions/start",
            headers=headers,
            json={
                "request_id": "pylon-capture",
                "command_id": CommandId.PYLON_CAPTURE_CURRENT.value,
                "parameters": {"pylon_id": 1},
            },
        )
        assert overview_service.requests == [5]
    assert len(pylon_service.captures) == 2
    assert pl_service.commands == []


def test_powerline_overview_readiness_rejection_is_retryable():
    status = _perception_status()
    status.handle_live_powerline(SimpleNamespace(lines=[object(), object(), object()]))
    client = _client(perception_status=status)

    response = client.post(
        "/commands/actions/start",
        headers=_headers(client),
        json={"request_id": "overview-not-ready", "command_id": CommandId.POWERLINE_OVERVIEW_UPDATE.value},
    ).json()

    assert response["accepted"] is False
    assert response["rejection"]["code"] == "degraded_state"
    assert response["rejection"]["retryable"] is True
    assert "at least 4 live powerline lines" in response["rejection"]["message"]


def test_pylon_capture_and_clear_use_onboard_service_without_browser_coordinates():
    pylon_service = _FakePylonService()
    client = _client(pylon_service=pylon_service)
    headers = _headers(client)

    captured = client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": "capture-pylon-1",
            "command_id": CommandId.PYLON_CAPTURE_CURRENT.value,
            "parameters": {"pylon_id": 1, "replace_existing": True, "x": 999, "y": 999},
        },
    ).json()
    cleared = client.post(
        "/commands/actions/start",
        headers=headers,
        json={"request_id": "clear-pylons", "command_id": CommandId.PYLON_OVERVIEW_CLEAR.value},
    ).json()

    assert captured["accepted"] is True
    assert pylon_service.captures == [(1, True)]
    assert captured["result"]["result"]["captured_pylon"]["id"] == 1
    assert cleared["accepted"] is True
    assert cleared["result"]["result"]["stored_pylon_overview"]["pylons"] == []
    assert pylon_service.clear_count == 1


def test_pylon_provider_rejection_preserves_exact_reason_and_final_state():
    class _RejectingPylonService(_FakePylonService):
        def capture_current(self, *, pylon_id, replace_existing, flight_id=""):
            del pylon_id, replace_existing, flight_id
            return {
                "success": False,
                "message": "horizontal speed must remain below the capture threshold for the full dwell time",
                "stored_pylon_overview": {"frame_id": "world", "pylons": []},
            }

    client = _client(pylon_service=_RejectingPylonService())
    response = client.post(
        "/commands/actions/start",
        headers=_headers(client),
        json={
            "request_id": "capture-pylon-moving",
            "command_id": CommandId.PYLON_CAPTURE_CURRENT.value,
            "parameters": {"pylon_id": 1},
        },
    ).json()

    assert response["accepted"] is False
    assert response["rejection"]["code"] == "degraded_state"
    assert "horizontal speed" in response["rejection"]["message"]
    assert response["result"]["result"]["stored_pylon_overview"]["pylons"] == []


def test_typed_pylon_status_distinguishes_partial_complete_and_gnss_only():
    cache = PerceptionStatusCache()
    stamp = SimpleNamespace(sec=1_800_000_000, nanosec=0)

    cache.handle_pylon_overview_status(
        SimpleNamespace(
            stamp=stamp,
            valid=False,
            pylon_count=1,
            pylon_ids=[2],
            overview_in_frame=True,
            overview_gnss_only=False,
            overview_source="operator_capture_memory_world",
            persistence_file_present=True,
            degraded_reason="pylon overview requires exactly two captured endpoints",
            overview=SimpleNamespace(frame_id="world", pylons=[SimpleNamespace(id=2, x=1.0, y=2.0)]),
        )
    )
    partial = cache.powerline_state().pylon_overview
    assert partial.valid is False
    assert partial.pylon_count == 1
    assert partial.pylon_ids == [2]
    assert partial.frame_id == "world"

    cache.handle_pylon_overview_status(
        SimpleNamespace(
            stamp=stamp,
            valid=True,
            pylon_count=2,
            pylon_ids=[1, 2],
            overview_in_frame=True,
            overview_gnss_only=False,
            overview_source="loaded_gnss_to_world",
            persistence_file_present=True,
            degraded_reason="",
            overview=SimpleNamespace(
                frame_id="world",
                pylons=[SimpleNamespace(id=1, x=0.0, y=0.0), SimpleNamespace(id=2, x=10.0, y=0.0)],
            ),
        )
    )
    complete = cache.powerline_state().pylon_overview
    assert complete.valid is True
    assert complete.overview_source == "loaded_gnss_to_world"

    cache.handle_pylon_overview_status(
        SimpleNamespace(
            stamp=stamp,
            valid=False,
            pylon_count=0,
            pylon_ids=[],
            overview_in_frame=False,
            overview_gnss_only=True,
            overview_source="gnss_only_unavailable",
            persistence_file_present=True,
            degraded_reason="GNSS pylon data cannot be reprojected into the active world frame",
            overview=SimpleNamespace(frame_id="world", pylons=[]),
        )
    )
    gnss_only = cache.powerline_state().pylon_overview
    assert gnss_only.overview_gnss_only is True
    assert gnss_only.degraded_reason.startswith("GNSS pylon data")


def test_typed_pylon_status_marks_unreceived_and_aged_data_explicitly():
    cache = PerceptionStatusCache(overview_stale_after_seconds=3.0)

    empty = cache.powerline_state().pylon_overview
    assert empty.freshness == "unknown"
    assert "has not been received" in empty.degraded_reason

    cache.handle_pylon_overview_status(
        SimpleNamespace(
            stamp=SimpleNamespace(sec=1_800_000_000, nanosec=0),
            valid=True,
            pylon_count=2,
            pylon_ids=[1, 2],
            overview_in_frame=True,
            overview_gnss_only=False,
            overview_source="loaded_gnss_to_world",
            persistence_file_present=True,
            degraded_reason="",
            overview=SimpleNamespace(
                frame_id="world",
                pylons=[SimpleNamespace(id=1, x=0.0, y=0.0), SimpleNamespace(id=2, x=10.0, y=0.0)],
            ),
        )
    )
    cache._last_pylon_update_at = datetime.now(timezone.utc) - timedelta(seconds=4)

    stale = cache.powerline_state().pylon_overview
    assert stale.freshness == "stale"
    assert stale.degraded_reason == "stored pylon overview status is stale"


def test_perception_commands_reject_in_mission_mode_and_custom_operation_active():
    pl_service = _FakePLMapperService()
    mission_client = _client(mission_active=True, pl_service=pl_service)
    mission_headers = _headers(mission_client)

    mission_response = mission_client.post(
        "/commands/actions/start",
        headers=mission_headers,
        json={"request_id": "pl-stop", "command_id": CommandId.PERCEPTION_PL_MAPPER_STOP.value},
    )

    operation_client = _client(operation_active=True, pl_service=pl_service)
    operation_headers = _headers(operation_client)
    operation_response = operation_client.post(
        "/commands/actions/start",
        headers=operation_headers,
        json={"request_id": "pl-pause", "command_id": CommandId.PERCEPTION_PL_MAPPER_PAUSE.value},
    )

    assert mission_response.json()["accepted"] is False
    assert "Mission mode" in mission_response.json()["rejection"]["message"]
    assert operation_response.json()["accepted"] is False
    assert "custom operation action is active" in operation_response.json()["rejection"]["message"]
    assert pl_service.commands == []


def test_perception_permissions_reconcile_stale_mission_active_when_px4_is_hold():
    pl_service = _FakePLMapperService()
    client = _client(mission_active=True, pl_service=pl_service, px4_state_provider=_VehicleStateProvider(nav_state="hold"))
    headers = _headers(client)

    status = client.get("/perception/status", headers=headers)
    response = client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": "pl-start-after-hold",
            "command_id": CommandId.PERCEPTION_PL_MAPPER_START.value,
            "parameters": {"reset": False},
        },
    )

    assert status.json()["latest"]["permissions"]["mutating_commands_allowed"] is True
    assert status.json()["latest"]["permissions"]["mutation_rejections"] == []
    assert response.json()["accepted"] is True
    assert pl_service.commands == [("start", False)]


def _origin_msg(timestamp=5_000_000, lat=55.3675, lon=10.4312, alt=12.0, valid=True):
    return SimpleNamespace(valid=valid, ref_timestamp=timestamp, ref_lat=lat, ref_lon=lon, ref_alt=alt)


def _capture_msg(*, sec=1796378400, fix=6, eph=0.014, profile="real"):
    return SimpleNamespace(
        format_version=3,
        profile=profile,
        captured_at=SimpleNamespace(sec=sec, nanosec=0),
        flight_id="2026-12-04T09-58-01Z",
        source="live_mapper_store",
        capture_origin=_origin_msg(),
        gnss_fix_type=fix,
        gnss_eph=eph,
        gnss_epv=0.021,
        position_eph=0.3,
        position_epv=0.4,
        dead_reckoning=False,
        item_count=4,
    )


def test_overview_status_carries_capture_records_origin_and_reasons():
    cache = PerceptionStatusCache(overview_stale_after_seconds=3.0)
    cache.handle_powerline_overview_status(
        SimpleNamespace(
            valid=False,
            overview_gnss_only=True,
            overview_source="loaded_from_disk",
            overview=None,
            profile="real",
            world_origin=_origin_msg(valid=False),
            capture=_capture_msg(),
            degraded_reason="the stored powerline overview cannot be placed in the world frame: the PX4 local position is stale (1.4 s old)",
        )
    )
    cache.handle_pylon_overview_status(
        SimpleNamespace(
            valid=True,
            pylon_count=2,
            pylon_ids=[1, 2],
            overview=SimpleNamespace(
                frame_id="world",
                pylons=[SimpleNamespace(id=1, x=0.0, y=1.0), SimpleNamespace(id=2, x=40.0, y=1.0)],
                world_origin=_origin_msg(),
            ),
            overview_in_frame=True,
            overview_gnss_only=False,
            overview_source="operator_capture",
            persistence_file_present=True,
            stamp=None,
            degraded_reason="",
            profile="real",
            captures=[_capture_msg(), _capture_msg(sec=1796378500, fix=6)],
        )
    )
    state = cache.powerline_state()
    assert state.stored_overview_profile == "real"
    assert state.stored_overview_capture is not None
    assert state.stored_overview_capture.captured_at == datetime(2026, 12, 4, 10, 0, tzinfo=timezone.utc)
    assert state.stored_overview_capture.gnss_fix == "RTK fixed"
    assert state.stored_overview_capture.capture_origin.ref_timestamp_us == 5_000_000
    assert state.stored_overview_world_origin.valid is False
    assert state.overview_capture_max_age_s == 43200.0
    assert state.pylon_overview.world_origin.valid is True
    assert [capture.captured_at.minute for capture in state.pylon_overview.captures] == [0, 1]
    # The provider's reason reaches the mission start rejections.
    assert cache.mission_overview_rejections()[0].endswith("the PX4 local position is stale (1.4 s old)")

    # Nothing stored: no capture record.
    cache.handle_powerline_overview_status(
        SimpleNamespace(valid=False, overview_gnss_only=False, overview_source="none", overview=None,
                        profile="real", world_origin=_origin_msg(valid=False),
                        capture=_capture_msg(sec=0), degraded_reason="no powerline overview is stored for profile 'real'")
    )
    assert cache.powerline_state().stored_overview_capture is None


def test_powerline_overview_clear_and_captures_carry_the_open_flight():
    overview_service = _FakeOverviewService()
    pylon_service = _FakePylonService()
    client = _client(overview_service=overview_service, pylon_service=pylon_service)
    cleared = client.post(
        "/commands/actions/start",
        headers=_headers(client),
        json={"request_id": "clear-powerline", "command_id": CommandId.POWERLINE_OVERVIEW_CLEAR.value},
    ).json()
    assert cleared["accepted"] is True, cleared
    assert cleared["result"]["result"]["message"] == "powerline overview cleared"
    assert overview_service.clear_count == 1

    updated = client.post(
        "/commands/actions/start",
        headers=_headers(client),
        json={"request_id": "overview-flight", "command_id": CommandId.POWERLINE_OVERVIEW_UPDATE.value, "parameters": {"timeout_s": 3}},
    ).json()
    assert updated["accepted"] is True, updated
    # The system daemon's open flight is recorded with the capture.
    assert overview_service.flight_ids == [FLIGHT_ID]


def test_powerline_overview_update_reports_the_providers_reason():
    class _RejectingOverviewService(_FakeOverviewService):
        def update(self, *, timeout_s, flight_id=""):
            return {
                "success": False,
                "message": "RTK not fixed: fix_type 3 (3D fix), receiver eph 1.20 m, epv 2.00 m; wait for the RTK base survey-in and corrections in QGroundControl until PX4 reports RTK fixed",
            }

    client = _client(overview_service=_RejectingOverviewService(), pl_service=_FakePLMapperService())
    response = client.post(
        "/commands/actions/start",
        headers=_headers(client),
        json={"request_id": "overview-rtk", "command_id": CommandId.POWERLINE_OVERVIEW_UPDATE.value, "parameters": {"timeout_s": 3}},
    ).json()
    assert response["accepted"] is False
    assert response["rejection"]["message"].startswith("RTK not fixed: fix_type 3")


def test_ros_overview_adapter_returns_the_rejection_message_and_passes_the_flight_id():
    adapter = RosPowerlineOverviewServiceAdapter(node_provider=lambda: None)
    calls = []

    def _call(service_type, service_name, *, timeout_sec, **fields):
        calls.append((service_name, fields))
        return SimpleNamespace(success=False, message="the PX4 origin or local position was reset during the capture")

    adapter._call = _call
    result = adapter.update(timeout_s=4, flight_id="2026-12-04T09-58-01Z")
    assert result == {"success": False, "message": "the PX4 origin or local position was reset during the capture"}
    assert calls[0][1] == {"timeout_s": 4, "flight_id": "2026-12-04T09-58-01Z"}


def test_cli_overviews_reports_capture_records_and_reasons():
    status = _perception_status()
    status.handle_powerline_overview_status(
        SimpleNamespace(
            valid=True,
            overview_gnss_only=False,
            overview_source="loaded_from_disk",
            overview=None,
            profile="real",
            world_origin=_origin_msg(),
            capture=_capture_msg(),
            degraded_reason="",
        )
    )
    client = _client(perception_status=status)
    body = client.get("/cli/overviews").json()
    assert body["powerline"]["valid"] is True
    assert body["powerline"]["profile"] == "real"
    assert body["powerline"]["capture"]["gnss_fix"] == "RTK fixed"
    assert body["powerline"]["capture"]["captured_at"].startswith("2026-12-04T10:00:00")
    assert body["powerline"]["world_origin"]["ref_timestamp_us"] == 5_000_000
    assert body["capture_max_age_s"] == 43200.0
    assert isinstance(body["mission_overview_rejections"], list)


def test_held_live_lines_are_not_a_current_detection():
    # Powerline.estimate: 1 measured, 2 predicted (paused), 3 frozen.
    cache = _perception_status()
    stamp = SimpleNamespace(sec=1796741287, nanosec=0)
    cache.handle_live_powerline(
        SimpleNamespace(lines=[object()] * 4, estimate=1, last_measurement_stamp=stamp)
    )
    measured = cache.powerline_state()
    assert measured.live_perception_status == "available"
    assert measured.latest["live_powerline_estimate"] == "measured"
    assert measured.latest["last_live_measurement_at"].startswith("2026-12-08T14:48:07")
    assert not any("not measured" in reason for reason in cache.powerline_capture_rejections())

    for estimate, label in ((3, "frozen"), (2, "predicted")):
        cache.handle_live_powerline(
            SimpleNamespace(lines=[object()] * 4, estimate=estimate, last_measurement_stamp=stamp)
        )
        held = cache.powerline_state()
        assert held.live_perception_status == f"held ({label})"
        assert held.latest["live_powerline_estimate"] == label
        assert f"live powerline lines are {label}, not measured" in cache.powerline_capture_rejections()

    # Publishers and recordings without the field are taken as they come.
    cache.handle_live_powerline(SimpleNamespace(lines=[object()] * 4))
    assert cache.powerline_state().live_perception_status == "available"
    assert cache.powerline_state().latest["live_powerline_estimate"] == "unspecified"


# W7 5.7d (N90, 2026-12-13): the overview store was refused with "at least 4
# live powerline lines are required" and nothing else; whether the mapper saw
# too little or the aircraft was not under the conductors (it was 7 m away, at
# its take-off spot) took the SIM bag to find out. The refusal now names the
# mapper's lines and where the aircraft was, in the journal and the GUI.

def _single_line(line_id, x, y, z, *, frame_id="drone", in_view=True):
    return SimpleNamespace(
        id=line_id,
        header=SimpleNamespace(frame_id=frame_id),
        pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=z)),
        projected_position=SimpleNamespace(x=x, y=y, z=z),
        in_field_of_view=in_view,
    )


def _aircraft_at(x, y, z, yaw_quaternion_z=0.0, yaw_quaternion_w=1.0):
    aggregator = RuntimeMapAggregator()
    aggregator.handle_combined_drone_awareness(
        SimpleNamespace(
            state=SimpleNamespace(
                pose=SimpleNamespace(
                    position=SimpleNamespace(x=x, y=y, z=z),
                    orientation=SimpleNamespace(w=yaw_quaternion_w, x=0.0, y=0.0, z=yaw_quaternion_z),
                )
            ),
            has_target=False,
            target_position_known=False,
            target=SimpleNamespace(),
        )
    )
    return aggregator


def test_line_count_refusal_names_the_mappers_lines_and_where_the_aircraft_was():
    status = _perception_status()
    status.handle_live_powerline(
        SimpleNamespace(lines=[_single_line(1, -5.71, -1.5, 6.32)], estimate=1)
    )
    overview_service = _FakeOverviewService()
    # yaw -0.47 rad: quaternion z = sin(-0.235), w = cos(-0.235)
    client = _client(
        perception_status=status,
        overview_service=overview_service,
        map_aggregator=_aircraft_at(5.21, -4.78, 2.96, yaw_quaternion_z=-0.2328, yaw_quaternion_w=0.9725),
    )
    response = client.post(
        "/commands/actions/start",
        headers=_headers(client),
        json={"request_id": "overview-one-line", "command_id": CommandId.POWERLINE_OVERVIEW_UPDATE.value},
    ).json()

    assert response["accepted"] is False
    message = response["rejection"]["message"]
    assert message.startswith(
        "at least 4 live powerline lines are required; the PL mapper has 1 live line (measured): "
        "id 1 at [-5.71, -1.50, 6.32] m (drone frame, in view)"
    ), message
    assert "the vehicle is at [5.21, -4.78, 2.96] m (world), heading -27 deg, pose " in message, message
    assert overview_service.requests == []


def test_provider_refusal_of_the_overview_also_names_the_lines_and_the_aircraft():
    class _RejectingOverviewService(_FakeOverviewService):
        def update(self, *, timeout_s, flight_id=""):
            return {"success": False, "message": "no fresh measured powerline sample"}

    status = _perception_status()
    status.handle_live_powerline(
        SimpleNamespace(
            lines=[_single_line(line_id, 1.0 * line_id, 0.5, 4.0, in_view=line_id != 4) for line_id in range(1, 5)],
            estimate=1,
        )
    )
    client = _client(
        perception_status=status,
        overview_service=_RejectingOverviewService(),
        map_aggregator=_aircraft_at(0.0, 1.0, 2.0),
    )
    message = client.post(
        "/commands/actions/start",
        headers=_headers(client),
        json={"request_id": "overview-provider", "command_id": CommandId.POWERLINE_OVERVIEW_UPDATE.value},
    ).json()["rejection"]["message"]

    assert message.startswith("no fresh measured powerline sample; the PL mapper has 4 live lines (measured): "), message
    assert "id 4 at [4.00, 0.50, 4.00] m (drone frame, out of view)" in message
    assert "the vehicle is at [0.00, 1.00, 2.00] m (world), heading 0 deg" in message


def test_refusal_without_a_drone_awareness_says_the_position_is_unknown():
    status = _perception_status()
    status.handle_live_powerline(SimpleNamespace(lines=[], estimate=1))
    client = _client(perception_status=status)
    message = client.post(
        "/commands/actions/start",
        headers=_headers(client),
        json={"request_id": "overview-no-pose", "command_id": CommandId.POWERLINE_OVERVIEW_UPDATE.value},
    ).json()["rejection"]["message"]

    assert "the PL mapper has no live lines (measured)" in message
    assert "the vehicle position is unknown (no drone awareness received)" in message


def test_live_lines_summary_before_any_sample_and_beyond_the_limit():
    cache = PerceptionStatusCache()
    assert cache.live_lines_summary() == "the PL mapper has published no live lines"
    cache.handle_live_powerline(
        SimpleNamespace(lines=[_single_line(i, 0.0, 0.0, 1.0) for i in range(10)], estimate=1)
    )
    summary = cache.live_lines_summary(limit=3)
    assert summary.startswith("the PL mapper has 10 live lines (measured): id 0 at [0.00, 0.00, 1.00] m"), summary
    assert summary.endswith("; 7 more"), summary
    # Recordings and publishers without line headers or poses still produce a summary.
    cache.handle_live_powerline(SimpleNamespace(lines=[object()]))
    assert cache.live_lines_summary() == (
        "the PL mapper has 1 live line (unspecified): id 0 at [0.00, 0.00, 0.00] m (unknown frame, out of view)"
    )

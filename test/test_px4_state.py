from datetime import datetime, timedelta, timezone
import logging
import sys
from types import SimpleNamespace
import types
import pytest

from fastapi.testclient import TestClient

from iii_drone_contracts import CommandId
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.operation_status import CustomOperationStatusCache
from iii_drone_runtime.api.mission_status import MissionStatusCache
from iii_drone_runtime.api.px4_adapter import PersistentPx4CommandAdapter, Px4CommandTransportStatus
from iii_drone_runtime.api.px4_state import (
    PX4_FAULT_FLAGS,
    FusedPx4StateProvider,
    HilSimBatteryChargeRelay,
    RosPx4StateCache,
    arming_checks_failed_reason,
    px4_flag_problems,
)
from test_px4_adapter import _FakeSystem


class _FakeCommandAdapter:
    def __init__(self, status: Px4CommandTransportStatus):
        self._status = status

    def status(self):
        return self._status


class _FailsafeFlags:
    __slots__ = ("_home_position_invalid", "_local_position_invalid")

    def __init__(self, *, home_position_invalid: bool = False):
        self._home_position_invalid = home_position_invalid
        self._local_position_invalid = False


def _command_status(**overrides):
    values = {
        "enabled": True,
        "endpoint": "udp://test",
        "connected": True,
        "source_availability": "available",
        "degraded_reason": None,
        "last_heartbeat_at": datetime.now(timezone.utc),
        "last_update_at": datetime.now(timezone.utc),
        "armed": True,
        "flight_mode": "HOLD",
        "nav_state": "hold",
        "in_air": True,
        "arming_checks_passed": True,
        "reconnect_attempts": 1,
        "last_error": None,
    }
    values.update(overrides)
    return Px4CommandTransportStatus(**values)


def _ros_cache(*, armed=True, in_air=True, nav_state=4, failsafe=False, executor_in_charge=0,
               stale_after_seconds=3.0):
    # A test that starts the whole app passes a longer window: start-up on a
    # loaded machine can outlast 3 s and age the status into staleness.
    cache = RosPx4StateCache(stale_after_seconds=stale_after_seconds)
    cache.handle_vehicle_status_message(
        SimpleNamespace(
            ARMING_STATE_ARMED=2,
            NAVIGATION_STATE_POSCTL=2,
            NAVIGATION_STATE_AUTO_MISSION=3,
            NAVIGATION_STATE_AUTO_LOITER=4,
            NAVIGATION_STATE_OFFBOARD=14,
            NAVIGATION_STATE_AUTO_TAKEOFF=17,
            NAVIGATION_STATE_AUTO_LAND=18,
            NAVIGATION_STATE_EXTERNAL1=23,
            NAVIGATION_STATE_EXTERNAL5=27,
            arming_state=2 if armed else 1,
            nav_state=nav_state,
            failsafe=failsafe,
            executor_in_charge=executor_in_charge,
            valid_nav_states_mask=(1 << 28) - 1,
            can_set_nav_states_mask=(1 << 28) - 1,
        )
    )
    cache.handle_vehicle_land_detected_message(SimpleNamespace(landed=not in_air))
    return cache


def test_ros_px4_state_cache_subscribes_to_px4_vehicle_topics(monkeypatch):
    package = types.ModuleType("px4_msgs")
    msg_module = types.ModuleType("px4_msgs.msg")
    rclpy_module = types.ModuleType("rclpy")
    qos_module = types.ModuleType("rclpy.qos")
    msg_module.VehicleStatus = object
    msg_module.VehicleLandDetected = str
    for name in ("BatteryStatus", "EstimatorStatus", "FailsafeFlags", "HomePosition", "ManualControlSetpoint", "SensorGps", "VehicleGlobalPosition", "VehicleLocalPosition"):
        setattr(msg_module, name, type(name, (), {}))
    qos_module.qos_profile_sensor_data = "sensor-data-qos"
    monkeypatch.setitem(sys.modules, "px4_msgs", package)
    monkeypatch.setitem(sys.modules, "px4_msgs.msg", msg_module)
    monkeypatch.setitem(sys.modules, "rclpy", rclpy_module)
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos_module)
    calls = []

    class _Node:
        def create_subscription(self, message_type, topic, callback, queue_size):
            calls.append((message_type, topic, callback, queue_size))
            return topic

    subscriptions = RosPx4StateCache().subscribe(_Node())

    assert subscriptions[:2] == ["/fmu/out/vehicle_status_v1", "/fmu/out/vehicle_land_detected"]
    assert len(subscriptions) == 10
    assert calls[0][0] is object
    assert calls[0][2].__name__ == "handle_vehicle_status_message"
    assert calls[1][0] is str
    assert calls[1][2].__name__ == "handle_vehicle_land_detected_message"
    assert calls[0][3] == "sensor-data-qos"
    assert calls[1][3] == "sensor-data-qos"


def test_hil_sim_battery_charge_relay_is_disabled_outside_hil():
    relay = HilSimBatteryChargeRelay(enabled=False)

    assert relay.subscribe(SimpleNamespace()) == []


def test_hil_sim_battery_charge_relay_republishes_from_transport_topic(monkeypatch):
    package = types.ModuleType("px4_msgs")
    msg_module = types.ModuleType("px4_msgs.msg")
    rclpy_module = types.ModuleType("rclpy")
    qos_module = types.ModuleType("rclpy.qos")
    message_type = type("SimBatteryCharge", (), {})
    msg_module.SimBatteryCharge = message_type
    qos_module.qos_profile_sensor_data = "sensor-data-qos"
    monkeypatch.setitem(sys.modules, "px4_msgs", package)
    monkeypatch.setitem(sys.modules, "px4_msgs.msg", msg_module)
    monkeypatch.setitem(sys.modules, "rclpy", rclpy_module)
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos_module)
    published = []
    calls = []

    class _Publisher:
        def publish(self, message):
            published.append(message)

    class _Node:
        def create_publisher(self, msg_type, topic, qos):
            calls.append(("publisher", msg_type, topic, qos))
            return _Publisher()

        def create_subscription(self, msg_type, topic, callback, qos):
            calls.append(("subscription", msg_type, topic, qos))
            self.callback = callback
            return "subscription-handle"

    node = _Node()
    handles = HilSimBatteryChargeRelay(enabled=True).subscribe(node)
    message = message_type()
    node.callback(message)

    assert len(handles) == 2
    assert calls == [
        ("publisher", message_type, "/fmu/in/sim_battery_charge", "sensor-data-qos"),
        ("subscription", message_type, "/hil/sim_battery_charge", "sensor-data-qos"),
    ]
    assert published == [message]


def test_fused_state_exposes_navigation_rc_estimator_and_battery_telemetry():
    cache = _ros_cache()
    cache.handle_gps_message(SimpleNamespace(fix_type=3, satellites_used=14, eph=0.42, epv=0.73))
    cache.handle_global_position_message(SimpleNamespace(lat=55.0, lon=10.0, alt=42.0))
    cache.handle_local_position_message(SimpleNamespace(xy_valid=True, z_valid=True))
    cache.handle_home_position_message(SimpleNamespace(lat=55.0, lon=10.0, alt=40.0))
    cache.handle_estimator_status_message(SimpleNamespace(gps_check_fail_flags=0, filter_fault_flags=0))
    cache.handle_failsafe_flags_message(_FailsafeFlags())
    cache.handle_manual_control_message(SimpleNamespace(valid=True))
    cache.handle_battery_status_message(SimpleNamespace(remaining=0.64, voltage_v=22.5, current_a=4.0, warning=0))
    provider = FusedPx4StateProvider(command_adapter=_FakeCommandAdapter(_command_status()), ros_state=cache)

    state = provider.state()

    assert state.gps_fix_type == 3
    assert state.satellites_used == 14
    assert state.horizontal_accuracy_m == 0.42
    assert state.local_position_valid is True
    assert state.global_position_valid is True
    assert state.home_position_valid is True
    assert state.estimator_healthy is True
    assert state.rc_link_available is True
    assert state.battery_remaining == 0.64
    assert state.latest["ros_uxrce"]["raw"]["vehicle_status"]["can_set_nav_states_mask"] == (1 << 28) - 1
    assert state.battery_power_w == 90.0
    assert "battery" in state.latest["ros_uxrce"]["telemetry"]["source_timestamps"]
    assert state.telemetry_fields["gps_fix_type"].source == "PX4 ROS/uXRCE:gps"
    assert state.telemetry_fields["gps_fix_type"].freshness == "fresh"
    assert state.telemetry_fields["battery_voltage_v"].source_availability == "available"


def test_streaming_failsafe_flags_restore_home_validity_for_late_runtime_start():
    cache = _ros_cache()
    cache.handle_failsafe_flags_message(_FailsafeFlags())
    provider = FusedPx4StateProvider(command_adapter=_FakeCommandAdapter(_command_status()), ros_state=cache)

    state = provider.state()

    assert state.home_position_valid is True
    assert state.telemetry_fields["home_position_valid"].freshness == "fresh"
    assert state.telemetry_fields["home_position_valid"].source == "PX4 ROS/uXRCE:failsafe_flags"


def test_each_telemetry_field_retains_independent_staleness():
    cache = _ros_cache()
    cache.handle_gps_message(SimpleNamespace(fix_type=3, satellites_used=12, eph=0.5, epv=0.8))
    cache.handle_battery_status_message(SimpleNamespace(remaining=0.5, voltage_v=22.5, current_a=3.0, warning=0))
    cache._telemetry_at["gps"] = datetime.now(timezone.utc) - timedelta(seconds=10)
    provider = FusedPx4StateProvider(command_adapter=_FakeCommandAdapter(_command_status()), ros_state=cache)

    state = provider.state()

    assert state.freshness == "fresh"
    assert state.telemetry_fields["gps_fix_type"].freshness == "stale"
    assert state.telemetry_fields["battery_remaining"].freshness == "fresh"


def test_safety_source_disagreement_is_attached_to_field_evidence():
    provider = FusedPx4StateProvider(
        command_adapter=_FakeCommandAdapter(_command_status(armed=True)),
        ros_state=_ros_cache(armed=False),
    )

    field = provider.state().telemetry_fields["armed"]

    assert field.disagreement is True
    assert field.source_availability == "degraded"


def test_fused_px4_state_prefers_ros_fields_and_exposes_source_diagnostics():
    provider = FusedPx4StateProvider(
        command_adapter=_FakeCommandAdapter(_command_status(flight_mode="HOLD", nav_state="hold")),
        ros_state=_ros_cache(nav_state=4),
    )

    state = provider.state()

    assert state.source_availability == "available"
    assert state.armed is True
    assert state.in_air is True
    assert state.nav_state == "hold"
    assert state.failsafe is False
    assert state.latest["command_transport"]["connected"] is True
    assert state.latest["ros_uxrce"]["available"] is True
    assert state.latest["ros_uxrce"]["executor_in_charge"] == 0
    assert state.latest["disagreements"] == []


def test_disagreement_marks_fused_state_degraded_and_blocks_dangerous_commands():
    provider = FusedPx4StateProvider(
        command_adapter=_FakeCommandAdapter(_command_status(armed=True, in_air=True, nav_state="hold")),
        ros_state=_ros_cache(armed=False, in_air=True, nav_state=4),
    )

    state = provider.state()

    assert state.source_availability == "degraded"
    assert state.latest["dangerous_commands_allowed"] is False
    assert state.latest["disagreements"] == [{"field": "armed", "mavsdk": True, "ros_uxrce": False}]
    assert "disagree" in provider.dangerous_command_rejection_reason()


def test_missing_ros_source_does_not_degrade_when_mavsdk_state_is_complete():
    missing = FusedPx4StateProvider(
        command_adapter=_FakeCommandAdapter(_command_status()),
        ros_state=RosPx4StateCache(),
    )
    state = missing.state()

    assert state.freshness == "fresh"
    assert state.source_availability == "available"
    assert state.latest["ros_uxrce"]["available"] is False
    assert missing.dangerous_command_rejection_reason() is None


def test_missing_or_stale_ros_source_blocks_when_mavsdk_state_is_incomplete():
    missing = FusedPx4StateProvider(
        command_adapter=_FakeCommandAdapter(_command_status(armed=None)),
        ros_state=RosPx4StateCache(),
    )
    assert "has not been received" in missing.dangerous_command_rejection_reason()

    stale_cache = _ros_cache()
    stale_cache._last_vehicle_status_at = datetime.now(timezone.utc) - timedelta(seconds=10)
    stale = FusedPx4StateProvider(
        command_adapter=_FakeCommandAdapter(_command_status(in_air=None)),
        ros_state=stale_cache,
    )
    assert "stale" in stale.dangerous_command_rejection_reason()


def test_stale_dds_topics_give_way_to_the_healthy_px4_link():
    """After a flight the DDS agent is stopped: the PX4 link's current state is used."""
    stale_cache = _ros_cache(armed=False, in_air=False)
    old = datetime.now(timezone.utc) - timedelta(minutes=20)
    stale_cache._last_vehicle_status_at = old
    stale_cache._last_land_detected_at = old
    provider = FusedPx4StateProvider(
        command_adapter=_FakeCommandAdapter(_command_status(armed=False, in_air=False, nav_state="mission")),
        ros_state=stale_cache,
    )

    state = provider.state()

    for field in ("armed", "in_air"):
        evidence = state.telemetry_fields[field]
        assert evidence.source == "MAVSDK" and evidence.freshness == "fresh", field
    assert state.armed is False and state.in_air is False
    assert state.latest["disagreements"] == []


def test_stale_dds_values_never_disagree_with_the_px4_link():
    stale_cache = _ros_cache(armed=True, in_air=True)
    stale_cache._last_vehicle_status_at = datetime.now(timezone.utc) - timedelta(seconds=30)
    stale_cache._last_land_detected_at = datetime.now(timezone.utc) - timedelta(seconds=30)
    provider = FusedPx4StateProvider(
        command_adapter=_FakeCommandAdapter(_command_status(armed=False, in_air=False)),
        ros_state=stale_cache,
    )

    state = provider.state()

    assert state.armed is False and state.in_air is False
    assert state.latest["disagreements"] == []
    assert provider.dangerous_command_rejection_reason() is None


def test_a_stale_px4_link_keeps_the_last_dds_values_marked_stale():
    stale_cache = _ros_cache(armed=False, in_air=False)
    old = datetime.now(timezone.utc) - timedelta(seconds=30)
    stale_cache._last_vehicle_status_at = old
    stale_cache._last_land_detected_at = old
    provider = FusedPx4StateProvider(
        command_adapter=_FakeCommandAdapter(_command_status(last_update_at=old)),
        ros_state=stale_cache,
    )

    evidence = provider.state().telemetry_fields["in_air"]

    assert evidence.source == "PX4 ROS/uXRCE" and evidence.freshness == "stale"


def test_registered_external_nav_state_uses_mode_label_before_fusion():
    provider = FusedPx4StateProvider(
        command_adapter=_FakeCommandAdapter(_command_status(flight_mode="UNKNOWN", nav_state="unknown")),
        ros_state=_ros_cache(nav_state=27),
        mode_label_provider=lambda nav_state_id: "custom_operation" if nav_state_id == 27 else None,
    )

    state = provider.state()

    assert state.freshness == "fresh"
    assert state.nav_state == "custom_operation"
    assert state.latest["ros_uxrce"]["raw"]["registered_nav_state_label"] == "custom_operation"
    assert state.latest["disagreements"] == []


def test_unregistered_external_nav_state_keeps_raw_nav_state_label():
    provider = FusedPx4StateProvider(
        command_adapter=_FakeCommandAdapter(_command_status(flight_mode="UNKNOWN", nav_state="unknown")),
        ros_state=_ros_cache(nav_state=27),
    )

    state = provider.state()

    assert state.nav_state == "nav_state_27"
    assert state.latest["disagreements"] == []


def test_runtime_api_labels_registered_custom_operation_external_mode():
    system = _FakeSystem()
    adapter = PersistentPx4CommandAdapter(
        endpoint="udp://test",
        system_factory=lambda endpoint: system,
        reconnect_backoff_seconds=0.01,
    )
    ros_state = _ros_cache(nav_state=27, stale_after_seconds=60.0)
    operation_status = CustomOperationStatusCache()
    operation_status.handle_message(
        SimpleNamespace(
            operation_active=False,
            active_operation="",
            operation_state_label="ready",
            custom_operation_modes_registered=True,
            required_modes=["custom_operation"],
            registered_modes=["custom_operation"],
            owned_mode="CustomOperation",
            mode_id=27,
            control_owner="custom_operation",
            cancel_available=False,
            degraded=False,
            degraded_reasons=[],
        )
    )
    app = create_app(
        settings=RuntimeApiSettings(
            runtime_id="test-runtime",
            runtime_name="Test Runtime",
        ),
        px4_adapter=adapter,
        px4_ros_state=ros_state,
        operation_status=operation_status,
    )

    with TestClient(app) as client:
        token = client.post("/session/login", json={}).json()["session_token"]
        vehicle = client.get("/vehicle/status", headers={"Authorization": f"Bearer {token}"})

    assert vehicle.status_code == 200
    assert vehicle.json()["nav_state"] == "custom_operation"
    assert vehicle.json()["latest"]["ros_uxrce"]["nav_state"] == "custom_operation"


@pytest.mark.parametrize("nav_state", [30, 31, 32, 33, 4, 34])
def test_runtime_api_preserves_mission_through_all_registered_cycle_modes(nav_state):
    keys = ["inspection_demo", "reach_cable", "cable_charging", "leave_cable"]
    cache = MissionStatusCache()
    cache.handle_message(SimpleNamespace(
        mission_active=True,
        mission_state_label="active",
        owned_mode="inspection_demo",
        control_owner="mission",
        modes=[SimpleNamespace(
            mode_key=key, display_name=key, mode_id=30 + index,
            mode_id_valid=True, registered=True,
            active=(nav_state == 30 + index),
        ) for index, key in enumerate(keys)],
        required_modes=keys,
        registered_modes=keys,
        required_modes_registered=True,
    ))
    client = TestClient(create_app(
        settings=RuntimeApiSettings(
            runtime_id="test-runtime", runtime_name="Test Runtime",
        ),
        px4_adapter=_FakeCommandAdapter(_command_status(
            nav_state="unknown", flight_mode="UNKNOWN",
        )),
        px4_ros_state=_ros_cache(nav_state=nav_state, stale_after_seconds=60.0),
        mission_status=cache,
    ))
    vehicle = client.get("/vehicle/status").json()
    mission = client.get("/mission/status").json()
    if nav_state in {30, 31, 32, 33}:
        assert vehicle["nav_state"] == "mission"
        assert mission["mission_state"] == "active"
        assert mission["latest"]["mission_active"] is True
    else:
        assert vehicle["nav_state"] != "mission"
        assert mission["mission_state"] == "idle"
        assert mission["latest"]["mission_active"] is False
    # Activation still targets the catalog entry, not whichever child is active.
    assert cache.mission_mode_id() == 30


def test_runtime_api_exposes_fused_vehicle_status_and_rejects_dangerous_px4_command_on_disagreement():
    system = _FakeSystem()
    adapter = PersistentPx4CommandAdapter(
        endpoint="udp://test",
        system_factory=lambda endpoint: system,
        reconnect_backoff_seconds=0.01,
        stale_after_seconds=30.0,
    )
    ros_state = _ros_cache(armed=False, in_air=False, nav_state=4, stale_after_seconds=60.0)
    app = create_app(
        settings=RuntimeApiSettings(
            runtime_id="test-runtime",
            runtime_name="Test Runtime",
        ),
        px4_adapter=adapter,
        px4_ros_state=ros_state,
    )

    with TestClient(app) as client:
        token = client.post("/session/login", json={}).json()["session_token"]
        headers = {"Authorization": f"Bearer {token}"}
        vehicle = client.get("/vehicle/status", headers=headers)
        rejected = client.post(
            "/commands/actions/start",
            headers=headers,
            json={"request_id": "px4-fused-1", "command_id": CommandId.PX4_ARM.value},
        )
        hold = client.post(
            "/commands/actions/start",
            headers=headers,
            json={"request_id": "px4-fused-2", "command_id": CommandId.PX4_HOLD.value},
        )

    assert vehicle.status_code == 200
    assert vehicle.json()["latest"]["ros_uxrce"]["available"] is True
    assert vehicle.json()["latest"]["command_transport"]["connected"] is True
    assert rejected.json()["accepted"] is False
    assert rejected.json()["rejection"]["code"] == "degraded_state"
    assert hold.json()["accepted"] is True


class _PX4FailsafeFlags(SimpleNamespace):
    """A FailsafeFlags message as rclpy builds it: fields by name, plus rosidl's `_check_fields` slot."""

    FIELDS = (
        "timestamp", "mode_req_other", "attitude_invalid", "local_position_invalid", "global_position_invalid",
        "home_position_invalid", "manual_control_signal_lost", "gcs_connection_lost", "battery_warning",
        "battery_unhealthy", "fd_motor_failure",
    )

    def __init__(self, **overrides):
        values = {name: False for name in self.FIELDS}
        values.update(timestamp=123, mode_req_other=0, battery_warning=0, manual_control_signal_lost=True)
        values.update(overrides)
        super().__init__(_check_fields=True, **values)

    @classmethod
    def get_fields_and_field_types(cls):
        return {name: "boolean" for name in cls.FIELDS}


_BATTERY_UNHEALTHY = PX4_FAULT_FLAGS["battery_unhealthy"]


def test_px4_fault_flags_name_why_px4_refuses_to_arm():
    """S023 (2026-12-13): PX4's battery status stopped, PX4 set battery_unhealthy and refused to
    arm; the fused state names it beside the arming-check result, and leaves out the link and
    mode requirements a healthy SIM aircraft has set (no RC, no GCS)."""
    cache = _ros_cache(armed=False, in_air=False)
    cache.handle_failsafe_flags_message(_PX4FailsafeFlags(battery_unhealthy=True, home_position_invalid=True))
    provider = FusedPx4StateProvider(command_adapter=_FakeCommandAdapter(_command_status()), ros_state=cache)

    state = provider.state()

    assert state.latest["px4_check_failures"] == [_BATTERY_UNHEALTHY, "no home position"]
    flags = state.latest["ros_uxrce"]["telemetry"]["failsafe_flags"]
    assert flags["battery_unhealthy"] is True
    assert flags["battery_warning"] == 0
    assert "check_fields" not in flags and "mode_req_other" not in flags and "timestamp" not in flags
    assert arming_checks_failed_reason(state) == (
        f"PX4 arming checks have not passed: PX4 reports {_BATTERY_UNHEALTHY}; no home position"
    )
    assert state.home_position_valid is False


def test_px4_battery_warning_levels_are_named():
    faults, validity = px4_flag_problems({"battery_warning": 2, "fd_motor_failure": True})
    assert faults == ["motor failure detected", "battery critical"]
    assert validity == []
    assert px4_flag_problems({"battery_warning": 0, "manual_control_signal_lost": True}) == ([], [])


def test_stale_px4_flags_name_nothing():
    cache = _ros_cache(armed=False, in_air=False)
    cache.handle_failsafe_flags_message(_PX4FailsafeFlags(battery_unhealthy=True))
    cache._telemetry_at["failsafe_flags"] = datetime.now(timezone.utc) - timedelta(seconds=10)
    provider = FusedPx4StateProvider(command_adapter=_FakeCommandAdapter(_command_status()), ros_state=cache)

    state = provider.state()

    assert state.latest["px4_check_failures"] == []
    assert arming_checks_failed_reason(state) == "PX4 arming checks have not passed"


def test_px4_faults_are_logged_once_per_change(caplog, monkeypatch):
    # ROS's launch logger class (launch_testing plugin) does not propagate.
    monkeypatch.setattr(logging.getLogger("iii_drone_runtime.px4_health"), "propagate", True)
    cache = _ros_cache(armed=False, in_air=False)
    with caplog.at_level(logging.INFO, logger="iii_drone_runtime.px4_health"):
        cache.handle_failsafe_flags_message(_PX4FailsafeFlags(local_position_invalid=True))
        for _ in range(3):
            cache.handle_failsafe_flags_message(_PX4FailsafeFlags(battery_unhealthy=True))
        cache.handle_failsafe_flags_message(_PX4FailsafeFlags())
        cache.handle_failsafe_flags_message(_PX4FailsafeFlags(battery_warning=1))
        cache.handle_failsafe_flags_message(_PX4FailsafeFlags(battery_warning=2))

    records = [(record.levelname, record.getMessage()) for record in caplog.records]
    assert records == [
        ("WARNING", f"PX4 reports {_BATTERY_UNHEALTHY} (disarmed: PX4 refuses to arm while it lasts)"),
        ("INFO", f"PX4 no longer reports {_BATTERY_UNHEALTHY} (still reported: none)"),
        ("INFO", "PX4 reports battery low (disarmed)"),
        ("WARNING", "PX4 reports battery critical (disarmed: PX4 refuses to arm while it lasts)"),
        ("INFO", "PX4 no longer reports battery low (still reported: battery critical)"),
    ]


def test_a_stopped_px4_battery_status_is_logged_once_and_its_return(caplog, monkeypatch):
    """S023: PX4 SITL's battery simulator stopped at an arm while PX4 ran on; III said nothing."""
    monkeypatch.setattr(logging.getLogger("iii_drone_runtime.px4_health"), "propagate", True)
    cache = _ros_cache(armed=True, in_air=True)
    cache.handle_battery_status_message(SimpleNamespace(remaining=0.99, voltage_v=24.3, current_a=-1.0, warning=0))
    t0 = cache._telemetry_at["battery"]
    with caplog.at_level(logging.INFO, logger="iii_drone_runtime.px4_health"):
        cache._last_vehicle_status_at = t0 + timedelta(seconds=4)
        cache.check_battery_status_stream(t0 + timedelta(seconds=4))  # within PX4's 5 s: nothing
        for later in (6, 7, 8):
            cache._last_vehicle_status_at = t0 + timedelta(seconds=later)
            cache.check_battery_status_stream(t0 + timedelta(seconds=later))
        cache.handle_battery_status_message(SimpleNamespace(remaining=0.99, voltage_v=24.3, current_a=-1.0, warning=0))
        cache.check_battery_status_stream()
        cache.check_battery_status_stream()

    records = [(record.levelname, record.getMessage()) for record in caplog.records]
    assert len(records) == 2
    assert records[0][0] == "WARNING"
    assert records[0][1].startswith("PX4's battery status stopped: none for 6.0 s (last at ")
    assert "while PX4's vehicle status runs on (armed)" in records[0][1]
    assert records[1][0] == "INFO" and records[1][1].startswith("PX4's battery status is back")


def test_battery_and_vehicle_status_stopping_together_is_not_logged(caplog, monkeypatch):
    """The DDS agent stops after every flight: both topics end together, which is no battery fault."""
    monkeypatch.setattr(logging.getLogger("iii_drone_runtime.px4_health"), "propagate", True)
    cache = _ros_cache(armed=False, in_air=False)
    cache.handle_battery_status_message(SimpleNamespace(remaining=0.99, voltage_v=24.3, current_a=-1.0, warning=0))
    t0 = cache._telemetry_at["battery"]
    cache._last_vehicle_status_at = t0
    with caplog.at_level(logging.INFO, logger="iii_drone_runtime.px4_health"):
        cache.check_battery_status_stream(t0 + timedelta(seconds=30))

    assert caplog.records == []

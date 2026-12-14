from datetime import datetime, timedelta, timezone
from types import SimpleNamespace

from fastapi.testclient import TestClient
import pytest

from iii_drone_contracts import (
    InspectionPreflight,
    InspectionPreflightItem,
    MissionDomainState,
    TelemetryFieldState,
    VehicleDomainState,
)
from iii_drone_runtime.api.app import (
    RuntimeApiSettings,
    _telemetry_field_ready,
    create_app,
    require_inspection_preflight,
)
from iii_drone_runtime.api.mission_status import MissionStatusCache
from iii_drone_runtime.api.system_adapter import RuntimeSystemStatus


def _mode(
    key: str,
    name: str,
    mode_id: int,
    *,
    active: bool = False,
    tree_running: bool = False,
    tree_finished: bool = False,
    tree_success: bool = False,
):
    return SimpleNamespace(
        stamp=SimpleNamespace(sec=1_800_000_000, nanosec=0),
        mode_key=key,
        display_name=name,
        mode_id=mode_id,
        mode_id_valid=True,
        registered=True,
        active=active,
        tree_running=tree_running,
        tree_finished=tree_finished,
        tree_success=tree_success,
        degraded=False,
        degraded_reason="",
    )


def _eligibility(*, eligible=True, reasons=None):
    return SimpleNamespace(
        stamp=SimpleNamespace(sec=1_800_000_000, nanosec=0),
        evaluable=True,
        eligible=eligible,
        side="positive",
        measured_lateral_clearance_m=2.4,
        required_lateral_clearance_m=2.0,
        between_pylons=True,
        distance_from_start_boundary_m=4.0,
        distance_to_end_boundary_m=7.0,
        pylon_span_margin_m=0.5,
        ingress_point_valid=True,
        ingress_point=SimpleNamespace(x=1.0, y=2.0, z=6.0),
        failure_reasons=reasons or [],
    )


def _catalog_identity(**overrides):
    identity = {
        "active_catalog_id": "inspection-production",
        "catalog_hash": "sha256:" + "a" * 64,
        "active_entry_hash": "sha256:" + "b" * 64,
        "active_specification_asset_id": "sha256:" + "e" * 64,
        "active_behavior_tree_asset_ids": ["sha256:" + "f" * 64],
        "default_catalog_id": "inspection-production",
        "configuration_profile": "sim",
        "classification": "production",
        "compatible_profiles": ["real", "opti_track", "sim"],
        "temporary_override": False,
        "experimental": False,
        "experimental_warning": "",
        "catalog_ready": True,
        "catalog_error": "",
    }
    identity.update(overrides)
    return identity


def _client(cache: MissionStatusCache) -> TestClient:
    return TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="test-runtime",
                runtime_name="Test Runtime",
            ),
            mission_status=cache,
        )
    )


def _headers(client: TestClient) -> dict[str, str]:
    token = client.post("/session/login", json={}).json()["session_token"]
    return {"Authorization": f"Bearer {token}"}


def test_inspection_preflight_rejects_all_failed_hard_gates_with_details():
    state = MissionDomainState(
        preflight=InspectionPreflight(
            ready=False,
            items=[
                InspectionPreflightItem(
                    key="gps",
                    label="3D GPS fix",
                    passed=False,
                    source="PX4 SensorGps",
                    detail="fix 2",
                ),
                InspectionPreflightItem(
                    key="manual_link",
                    label="RC/manual-control link",
                    passed=False,
                    hard_gate=False,
                    source="PX4 ManualControlSetpoint",
                ),
                InspectionPreflightItem(
                    key="storage",
                    label="Recording storage",
                    passed=False,
                    source="rosbag filesystem",
                    detail="critically low storage",
                ),
            ],
        )
    )

    with pytest.raises(
        RuntimeError,
        match="3D GPS fix: fix 2; Recording storage: critically low storage",
    ):
        require_inspection_preflight(state)

    assert state.preflight.advisory_acknowledgement_policy == "informational"
    assert state.preflight.items[1].hard_gate is False


def test_latched_home_position_remains_ready_after_its_source_timestamp_ages():
    vehicle = VehicleDomainState(
        telemetry_fields={
            "home_position_valid": TelemetryFieldState(
                value=True,
                source="PX4 ROS/uXRCE:home_position",
                freshness="stale",
                source_availability="available",
            )
        }
    )

    assert _telemetry_field_ready(vehicle, "home_position_valid", require_fresh=False) is True
    assert _telemetry_field_ready(vehicle, "home_position_valid") is False


def test_mission_status_cache_represents_missing_topic_explicitly():
    state = MissionStatusCache().state()

    assert state.source_availability == "unavailable"
    assert state.required_modes_registered is False
    assert "not been received" in state.degraded_reason


def test_registered_mode_identities_require_fresh_valid_registration():
    now = [datetime.now(timezone.utc)]
    cache = MissionStatusCache(clock=lambda: now[0])
    assert cache.registered_mode_ids() == frozenset()
    modes = [_mode(key, key, 30 + index) for index, key in enumerate(
        ["inspection_demo", "reach_cable", "cable_charging", "leave_cable"]
    )]
    unregistered = _mode("unregistered", "Unregistered", 40)
    unregistered.registered = False
    invalid = _mode("invalid", "Invalid", 41)
    invalid.mode_id_valid = False
    malformed = _mode("malformed", "Malformed", None)
    cache.handle_message(SimpleNamespace(
        owned_mode="inspection_demo", modes=modes + [unregistered, invalid, malformed],
    ))
    assert cache.registered_mode_ids() == frozenset({30, 31, 32, 33})
    assert cache.mission_mode_id() == 30
    now[0] += timedelta(seconds=3)
    assert cache.registered_mode_ids() == frozenset()
    assert cache.mission_mode_id() is None


def test_mission_status_cache_exposes_activation_preconditions():
    cache = MissionStatusCache()
    cache.set_system_running(True)
    cache.handle_message(
        SimpleNamespace(
            **_catalog_identity(),
            mission_active=False,
            mission_state_label="ready",
            required_modes=["first", "second"],
            registered_modes=["first"],
            owned_mode="executor",
            modes=[_mode("executor", "Executor", 77)],
            control_owner="mission",
            ready=False,
            degraded=True,
            degraded_reasons=["second mode not registered"],
            required_modes_registered=False,
        )
    )

    state = cache.state()

    assert state.active_spec_id == "inspection-production"
    assert state.specification.specification_asset_id == "sha256:" + "e" * 64
    assert state.specification.behavior_tree_asset_ids == ["sha256:" + "f" * 64]
    assert state.required_modes_registered is False
    assert state.latest["registered_modes"] == ["first"]
    assert state.latest["mode_id"] == 77
    assert cache.mission_mode_id() == 77
    assert state.modes[0].mode_key == "executor"
    assert state.modes[0].mode_id == 77
    assert state.modes[1].mode_key == "first"
    assert state.modes[1].freshness == "unknown"
    assert state.modes[2].mode_key == "second"
    assert state.modes[2].degraded_reason == "typed mission mode status is missing"
    assert state.latest["activation_allowed"] is False
    assert "required mission modes are not registered" in state.latest["activation_rejections"]


def test_runtime_api_exposes_mission_status_domain():
    class _RunningSystemAdapter:
        daemon_client = SimpleNamespace()

        def status(self):
            return RuntimeSystemStatus(
                api_state="up",
                daemon_systemd_state="active",
                daemon_socket_state="responding",
                runtime_booted=True,
                system_active=True,
            )

    cache = MissionStatusCache()
    cache.handle_message(
        SimpleNamespace(
            **_catalog_identity(),
            mission_active=True,
            mission_state_label="active",
            required_modes=["executor"],
            registered_modes=["executor"],
            owned_mode="executor",
            modes=[_mode("executor", "Inspection Demo", 77, active=True, tree_running=True)],
            control_owner="mission",
            ready=True,
            degraded=False,
            degraded_reasons=[],
            required_modes_registered=True,
        )
    )
    client = TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="test-runtime",
                runtime_name="Test Runtime",
            ),
            system_adapter=_RunningSystemAdapter(),
            mission_status=cache,
        )
    )

    response = client.get("/mission/status", headers=_headers(client))

    assert response.status_code == 200
    payload = response.json()
    assert payload["active_spec_id"] == "inspection-production"
    assert payload["required_modes_registered"] is True
    assert payload["latest"]["activation_allowed"] is True
    assert payload["modes"] == [
        {
            "mode_key": "executor",
            "display_name": "Inspection Demo",
            "mode_id": 77,
            "registered": True,
            "active": True,
            "tree_running": True,
            "tree_finished": False,
            "tree_success": None,
            "source_timestamp": "2027-01-15T08:00:00Z",
            "freshness": "fresh",
            "degraded_reason": None,
        }
    ]


def test_mission_status_exposes_catalog_identity_override_and_load_failure():
    cache = MissionStatusCache()
    cache.set_system_running(True)
    cache.handle_message(
        SimpleNamespace(
            **_catalog_identity(
                active_catalog_id="reach-charge-leave-experimental",
                catalog_hash="sha256:" + "c" * 64,
                active_entry_hash="sha256:" + "d" * 64,
                configuration_profile="real",
                classification="experimental",
                temporary_override=True,
                experimental=True,
                experimental_warning="EXPERIMENTAL mission selected for this runtime session",
                catalog_ready=False,
                catalog_error="catalog signature does not match the paired release manifest",
            ),
            mission_active=False,
            mission_state_label="not_ready",
            required_modes=["inspection_demo"],
            registered_modes=["inspection_demo"],
            owned_mode="inspection_demo",
            modes=[_mode("inspection_demo", "Inspection Demo", 30)],
            control_owner="",
            ready=False,
            degraded=True,
            degraded_reasons=[],
            required_modes_registered=True,
        )
    )

    state = cache.state()

    assert state.specification.catalog_id == "reach-charge-leave-experimental"
    assert state.specification.catalog_hash == "sha256:" + "c" * 64
    assert state.specification.entry_hash == "sha256:" + "d" * 64
    assert state.specification.default_catalog_id == "inspection-production"
    assert state.specification.temporary_override is True
    assert state.specification.experimental is True
    assert state.specification.active_profile == "real"
    assert state.specification.catalog_ready is False
    assert state.specification.load_error.startswith("catalog signature")
    assert "installed mission catalog is not ready" in state.latest["activation_rejections"]


def test_mission_status_reports_the_persisted_selection_and_its_last_refusal():
    cache = MissionStatusCache()
    cache.set_system_running(True)
    cache.handle_message(
        _ready_status(
            selection_source="fallback",
            selection_note="the stored mission selection field-hover changed since it was selected",
            selection_persisted=True,
            selection_store="/home/iii/.local/state/iii/mission/selection.json",
            last_selection_refusal="mission selection refused: PX4 reports the vehicle armed",
            last_selection_refusal_stamp=SimpleNamespace(sec=1_765_281_600, nanosec=0),
        )
    )
    specification = cache.state().specification
    assert specification.selection_source == "fallback"
    assert specification.selection_note.startswith("the stored mission selection field-hover")
    assert specification.selection_persisted is True
    assert specification.last_selection_refusal.endswith("vehicle armed")
    assert specification.last_selection_refusal_at.year == 2025
    assert cache.state().latest["selection_source"] == "fallback"


def test_mission_status_says_why_the_last_mission_ended():
    cache = MissionStatusCache()
    cache.handle_message(
        _ready_status(
            exit_reason="operator mode change",
            exit_px4_nav_state=4,
            exit_stamp=SimpleNamespace(sec=1_765_281_600, nanosec=0),
        )
    )
    latest = cache.state().latest
    assert latest["exit_reason"] == "operator mode change"
    assert latest["exit_at"].startswith("2025-12-09T")

    cache.handle_message(_ready_status(exit_reason="", exit_stamp=SimpleNamespace(sec=0, nanosec=0)))
    assert cache.state().latest["exit_reason"] is None
    assert cache.state().latest["exit_at"] is None


def test_mission_status_of_an_older_executor_reports_an_unknown_selection():
    cache = MissionStatusCache()
    cache.handle_message(_ready_status())
    specification = cache.state().specification
    assert specification.selection_source == "unknown"
    assert specification.selection_persisted is None
    assert specification.last_selection_refusal is None
    assert specification.last_selection_refusal_at is None


def test_registry_exposes_all_inspection_modes_with_live_ids_and_tree_state():
    cache = MissionStatusCache()
    cache.set_system_running(True)
    modes = [
        _mode("inspection_demo", "Inspection Demo", 30, active=True, tree_running=True),
        _mode("reach_cable", "Reach Cable", 31),
        _mode("cable_charging", "Cable Charging", 32, tree_finished=True, tree_success=True),
        _mode("leave_cable", "Leave Cable", 33),
    ]
    cache.handle_message(
        SimpleNamespace(
            **_catalog_identity(),
            mission_active=True,
            mission_state_label="active",
            required_modes=[mode.mode_key for mode in modes],
            registered_modes=[mode.mode_key for mode in modes],
            owned_mode="inspection_demo",
            modes=modes,
            control_owner="mission",
            ready=True,
            degraded=False,
            degraded_reasons=[],
            required_modes_registered=True,
        )
    )

    state = cache.state()

    assert [(mode.mode_key, mode.display_name, mode.mode_id) for mode in state.modes] == [
        ("inspection_demo", "Inspection Demo", 30),
        ("reach_cable", "Reach Cable", 31),
        ("cable_charging", "Cable Charging", 32),
        ("leave_cable", "Leave Cable", 33),
    ]
    assert state.modes[0].active is True
    assert state.modes[0].tree_running is True
    assert state.modes[2].tree_finished is True
    assert state.modes[2].tree_success is True
    assert cache.mode_id("leave_cable") == 33


def test_intent_completion_reconstructs_from_finished_modes_after_runtime_reconnect():
    cache = MissionStatusCache()
    cache.set_system_running(True)
    modes = [
        _mode("inspection_demo", "Inspection Demo", 30, active=True, tree_running=True),
        _mode("reach_cable", "Reach Cable", 31, tree_finished=True, tree_success=True),
        _mode("cable_charging", "Cable Charging", 32, tree_finished=True, tree_success=True),
        _mode("leave_cable", "Leave Cable", 33, tree_finished=True, tree_success=True),
    ]
    intents = [
        SimpleNamespace(intent_key=key, service_name=f"/{key}", flag_name=key, value=True, sequence_id=index, lifecycle="acknowledged_onboard", detail="accepted")
        for index, key in enumerate(("trigger_recharge_now", "stay_on_cable", "interrupt_recharging_now"), 1)
    ]
    cache.handle_message(SimpleNamespace(
        **_catalog_identity(),
        mission_active=True,
        mission_state_label="active",
        required_modes=[mode.mode_key for mode in modes],
        registered_modes=[mode.mode_key for mode in modes],
        owned_mode="inspection_demo",
        modes=modes,
        intents=intents,
        control_owner="mission",
        ready=True,
        degraded=False,
        degraded_reasons=[],
        required_modes_registered=True,
    ))

    state = cache.state()

    assert {intent.intent_key: intent.lifecycle for intent in state.intents} == {
        "trigger_recharge_now": "completed",
        "stay_on_cable": "completed",
        "interrupt_recharging_now": "completed",
    }


def test_registry_becomes_explicitly_stale_without_updates():
    now = datetime(2026, 8, 12, tzinfo=timezone.utc)
    cache = MissionStatusCache(stale_after=timedelta(seconds=2), clock=lambda: now)
    cache.handle_message(
        SimpleNamespace(
            **_catalog_identity(),
            mission_active=False,
            mission_state_label="ready",
            required_modes=["inspection_demo"],
            registered_modes=["inspection_demo"],
            owned_mode="inspection_demo",
            modes=[_mode("inspection_demo", "Inspection Demo", 30)],
            control_owner="",
            ready=True,
            degraded=False,
            degraded_reasons=[],
            required_modes_registered=True,
        )
    )
    now += timedelta(seconds=3)

    state = cache.state()

    assert state.freshness == "stale"
    assert state.source_availability == "degraded"
    assert state.modes[0].freshness == "stale"
    assert "mission mode registry is stale" in state.latest["activation_rejections"]


def test_mission_status_exposes_authoritative_inspection_start_eligibility():
    cache = MissionStatusCache()
    cache.set_system_running(True)
    cache.handle_message(
        SimpleNamespace(
            **_catalog_identity(),
            mission_active=False,
            mission_state_label="ready",
            required_modes=["inspection_demo"],
            registered_modes=["inspection_demo"],
            owned_mode="inspection_demo",
            modes=[_mode("inspection_demo", "Inspection Demo", 30)],
            inspection_start_eligibility=_eligibility(),
            control_owner="",
            ready=True,
            degraded=False,
            degraded_reasons=[],
            required_modes_registered=True,
        )
    )

    state = cache.state()

    eligibility = state.inspection_start_eligibility
    assert eligibility is not None
    assert eligibility.eligible is True
    assert eligibility.side == "positive"
    assert eligibility.measured_lateral_clearance_m == 2.4
    assert eligibility.required_lateral_clearance_m == 2.0
    assert eligibility.ingress_x == 1.0
    assert eligibility.ingress_y == 2.0
    assert eligibility.ingress_z == 6.0
    assert state.latest["activation_allowed"] is True


def test_ineligible_geometry_is_an_exact_mission_activation_rejection():
    cache = MissionStatusCache()
    cache.set_system_running(True)
    cache.handle_message(
        SimpleNamespace(
            **_catalog_identity(),
            mission_active=False,
            mission_state_label="ready",
            required_modes=["inspection_demo"],
            registered_modes=["inspection_demo"],
            owned_mode="inspection_demo",
            modes=[_mode("inspection_demo", "Inspection Demo", 30)],
            inspection_start_eligibility=_eligibility(
                eligible=False,
                reasons=["aircraft is inside the corridor or lacks the required outer-conductor clearance"],
            ),
            control_owner="",
            ready=True,
            degraded=False,
            degraded_reasons=[],
            required_modes_registered=True,
        )
    )

    state = cache.state()

    assert state.inspection_start_eligibility.eligible is False
    assert state.latest["activation_rejections"] == [
        "aircraft is inside the corridor or lacks the required outer-conductor clearance"
    ]


def test_corridor_geometry_does_not_gate_a_mission_without_an_inspection_start():
    cache = MissionStatusCache()
    cache.set_system_running(True)
    cache.handle_message(
        SimpleNamespace(
            **_catalog_identity(),
            mission_active=False,
            mission_state_label="ready",
            required_modes=["ot_cycle_takeoff"],
            registered_modes=["ot_cycle_takeoff"],
            owned_mode="ot_cycle_takeoff",
            modes=[_mode("ot_cycle_takeoff", "OT Takeoff", 30)],
            inspection_start_eligibility=_eligibility(
                eligible=False,
                reasons=["stored powerline overview is unavailable"],
            ),
            control_owner="",
            ready=True,
            degraded=False,
            degraded_reasons=[],
            required_modes_registered=True,
        )
    )

    state = cache.state()

    assert state.latest["activation_rejections"] == []
    assert state.latest["activation_allowed"] is True


def _ready_status(**fields):
    return SimpleNamespace(
        **_catalog_identity(),
        mission_active=False,
        mission_state_label="ready",
        required_modes=["inspection_demo"],
        registered_modes=["inspection_demo"],
        owned_mode="field_hover",
        modes=[_mode("field_hover", "Field Hover", 31)],
        control_owner="",
        ready=True,
        degraded=False,
        degraded_reasons=[],
        required_modes_registered=True,
        **fields,
    )


def test_a_missing_capability_is_an_exact_mission_activation_rejection():
    # The camera is missing: the executor reports the selected mission's
    # missing perception; the GUI start is refused with the same reason.
    reason = (
        "mission inspection-production needs perception, which is not active "
        "(cable_camera_manager: inactive); see `iii system status`"
    )
    cache = MissionStatusCache()
    cache.set_system_running(True)
    cache.handle_message(
        _ready_status(
            required_capabilities=["overview", "payload", "perception"],
            missing_capabilities=["perception"],
            capability_reason=reason,
        )
    )

    state = cache.state()

    assert state.latest["activation_rejections"] == [reason]
    assert state.latest["activation_allowed"] is False
    assert state.latest["missing_capabilities"] == ["perception"]
    assert state.latest["required_capabilities"] == ["overview", "payload", "perception"]


def test_a_mission_needing_no_capability_is_not_gated_on_them():
    cache = MissionStatusCache()
    cache.set_system_running(True)
    cache.handle_message(_ready_status(required_capabilities=[], missing_capabilities=[], capability_reason=""))

    state = cache.state()

    assert state.latest["activation_rejections"] == []
    assert state.latest["activation_allowed"] is True


def test_a_missing_capability_rejection_names_supervisions_reason():
    from iii_drone_runtime.api.supervision_health import SupervisionHealthCache

    health = SupervisionHealthCache()
    health.handle_message(SimpleNamespace(subsystems=[
        SimpleNamespace(subsystem_id="cable_camera", ready=False,
                        reason="failed: exited with rc 1; automatic recovery gave up after 5 of 5 attempts"),
        SimpleNamespace(subsystem_id="mmwave", ready=True, reason=""),
    ]))
    reason = "mission inspection-production needs perception, which is not active (cable_camera_manager: inactive)"
    cache = MissionStatusCache(capability_reasons=health.capability_reasons)
    cache.set_system_running(True)
    cache.handle_message(_ready_status(
        required_capabilities=["perception"], missing_capabilities=["perception"], capability_reason=reason,
    ))

    assert cache.state().latest["activation_rejections"] == [
        reason + "; supervision: cable_camera: failed: exited with rc 1; automatic recovery gave up after 5 of 5 "
        "attempts"
    ]

    # Recovered: readiness returns by itself (the executor's capability monitor).
    cache.handle_message(_ready_status(required_capabilities=["perception"], missing_capabilities=[],
                                       capability_reason=""))
    assert cache.state().latest["activation_allowed"] is True


def test_mission_status_reports_a_cancelled_mission_start():
    cache = MissionStatusCache()
    cache.handle_message(
        _ready_status(
            start_cancelled_mission_id="reach-charge-leave-experimental",
            start_cancelled_elapsed_s=0.6000001,
            start_cancelled_px4_nav_state=2,
            start_cancelled_stamp=SimpleNamespace(sec=1_765_281_600, nanosec=0),
        )
    )
    latest = cache.state().latest
    assert latest["start_cancelled_at"].startswith("2025-12-09T")
    assert latest["start_cancelled_mission_id"] == "reach-charge-leave-experimental"
    assert latest["start_cancelled_elapsed_s"] == 0.6
    assert latest["start_cancelled_px4_nav_state"] == 2

    cache.handle_message(_ready_status(start_cancelled_stamp=SimpleNamespace(sec=0, nanosec=0)))
    assert cache.state().latest["start_cancelled_at"] is None

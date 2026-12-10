from types import SimpleNamespace

import pytest

from iii_drone_contracts import CommandId, CommandRequest, HandlerPermission, MissionDomainState
from iii_drone_runtime.api.dispatch import DispatchRegistry
from iii_drone_runtime.api.events import RuntimeEventLog
from iii_drone_runtime.api.mission_catalog import (
    MissionCatalogCommandHandlers,
    MissionCatalogSelectionGate,
    _catalog_id,
    _validate_selection_evidence,
)


class FakeCatalogService:
    def __init__(self):
        self.selections = []

    def catalog(self, *, include_incompatible):
        entries = [
            {
                "id": "inspection-production",
                "classification": "production",
                "available": True,
                "dependencies": ["sha256:" + "a" * 64],
            },
            {
                "id": "inspection-test",
                "classification": "test",
                "available": False,
                "unavailable_reason": "incompatible with profile real",
                "dependencies": ["sha256:" + "b" * 64],
            },
        ]
        if not include_incompatible:
            entries = entries[:1]
        return {
            "schema": "iii.mission-catalog/v1",
            "catalog_hash": "sha256:" + "c" * 64,
            "scope": "local",
            "active_profile": "real",
            "entries": entries,
        }

    def select(self, *, catalog_id, use_default):
        self.selections.append((catalog_id, use_default))
        return {
            "success": True,
            "message": "selected",
            "active_catalog_id": "inspection-production" if use_default else catalog_id,
            "active_catalog_hash": "sha256:" + "c" * 64,
            "active_entry_hash": "sha256:" + "d" * 64,
            "active_specification_asset_id": "sha256:" + "e" * 64,
            "active_behavior_tree_asset_ids": ["sha256:" + "f" * 64],
            "temporary_override": not use_default,
            "warning": "EXPERIMENTAL mission" if catalog_id == "inspection-experimental" else None,
        }


def _state(*, mission_active=False, operation_active=False, freshness="fresh"):
    mission = MissionDomainState(
        source_label="mission",
        freshness=freshness,
        source_availability="available",
        latest={"mission_active": mission_active},
    )
    operation = SimpleNamespace(
        freshness=freshness,
        latest={"operation_active": operation_active},
    )
    vehicle = SimpleNamespace(
        freshness=freshness,
        source_availability="available",
        armed=False,
        in_air=False,
        nav_state="hold",
    )
    return mission, operation, vehicle


def _handlers(*, profile="sim", mission_active=False, operation_active=False, vehicle=None):
    mission, operation, default_vehicle = _state(
        mission_active=mission_active,
        operation_active=operation_active,
    )
    service = FakeCatalogService()
    gate = MissionCatalogSelectionGate(
        profile=profile,
        mission_state_provider=lambda: mission,
        operation_state_provider=lambda: operation,
        vehicle_state_provider=lambda: vehicle or default_vehicle,
    )
    event_log = RuntimeEventLog()
    handlers = MissionCatalogCommandHandlers(
        service=service,
        status_provider=lambda: mission,
        selection_gate=gate,
        event_log=event_log,
    )
    return handlers, service, event_log


def _request(command_id, parameters=None):
    return CommandRequest(
        request_id=f"test-{command_id}",
        command_id=command_id,
        parameters=parameters or {},
    )


def test_registry_declares_read_and_runtime_mutation_permissions():
    handlers, _service, _events = _handlers()
    registry = DispatchRegistry.empty()
    handlers.register(registry)
    assert registry.action_permission(CommandId.MISSION_CATALOG_STATUS.value) == HandlerPermission.READ_ONLY
    assert registry.action_permission(CommandId.MISSION_CATALOG_LIST.value) == HandlerPermission.READ_ONLY
    assert registry.action_permission(CommandId.MISSION_CATALOG_SHOW.value) == HandlerPermission.READ_ONLY
    assert registry.action_permission(CommandId.MISSION_CATALOG_SELECT.value) == HandlerPermission.RUNTIME_MUTATION


def test_list_all_and_show_expose_metadata_without_target_paths():
    handlers, _service, _events = _handlers()
    listed = handlers.handle(
        _request(CommandId.MISSION_CATALOG_LIST.value, {"all": True})
    )
    assert listed.accepted is True
    assert len(listed.result["catalog"]["entries"]) == 2
    assert listed.result["catalog"]["entries"][1]["unavailable_reason"]
    shown = handlers.handle(
        _request(
            CommandId.MISSION_CATALOG_SHOW.value,
            {"catalog_id": "inspection-production", "all": True},
        )
    )
    assert shown.accepted is True
    assert shown.result["entry"]["id"] == "inspection-production"
    assert "/home/" not in str(shown.result)


def test_sim_selection_requires_no_active_mission_or_operation():
    handlers, service, events = _handlers(profile="sim")
    selected = handlers.handle(
        _request(CommandId.MISSION_CATALOG_SELECT.value, {"catalog_id": "inspection-experimental"})
    )
    assert selected.accepted is True
    assert service.selections == [("inspection-experimental", False)]
    assert "WARNING: EXPERIMENTAL" in selected.message
    decision = events.recent()[-1]
    assert decision.details["active_catalog_id"] == "inspection-experimental"
    assert decision.details["active_specification_asset_id"] == "sha256:" + "e" * 64
    assert decision.details["active_behavior_tree_asset_ids"] == ["sha256:" + "f" * 64]

    handlers, _, _ = _handlers(profile="sim", mission_active=True)
    assert handlers.handle(
        _request(CommandId.MISSION_CATALOG_SELECT.value, {"catalog_id": "inspection-production"})
    ).accepted is False
    handlers, _, _ = _handlers(profile="sim", operation_active=True)
    assert handlers.handle(
        _request(CommandId.MISSION_CATALOG_SELECT.value, {"catalog_id": "inspection-production"})
    ).accepted is False


def test_hil_selection_ignores_virtual_vehicle_armed_state():
    _mission, _operation, vehicle = _state()
    vehicle.armed = True
    vehicle.in_air = True
    vehicle.freshness = "stale"
    handlers, service, _events = _handlers(profile="hil", vehicle=vehicle)
    response = handlers.handle(
        _request(CommandId.MISSION_CATALOG_SELECT.value, {"catalog_id": "inspection-production"})
    )
    assert response.accepted is True
    assert service.selections == [("inspection-production", False)]


@pytest.mark.parametrize(
    ("overrides", "reason"),
    [
        ({"freshness": "stale"}, "PX4 vehicle state is stale"),
        ({"source_availability": "degraded"}, "PX4 vehicle state is degraded"),
        ({"armed": True}, "not confirmed disarmed"),
        ({"in_air": True}, "not confirmed landed"),
        ({"nav_state": "mission"}, "not maintenance-safe"),
    ],
)
def test_real_selection_enforces_full_maintenance_state(overrides, reason):
    _mission, _operation, vehicle = _state()
    for key, value in overrides.items():
        setattr(vehicle, key, value)
    handlers, service, _events = _handlers(profile="real", vehicle=vehicle)
    response = handlers.handle(
        _request(CommandId.MISSION_CATALOG_SELECT.value, {"catalog_id": "inspection-production"})
    )
    assert response.accepted is False
    assert reason in response.message
    assert service.selections == []


def test_select_default_is_explicit_and_paths_are_rejected():
    handlers, service, _events = _handlers(profile="sim")
    response = handlers.handle(
        _request(CommandId.MISSION_CATALOG_SELECT.value, {"default": True})
    )
    assert response.accepted is True
    assert service.selections == [("", True)]
    with pytest.raises(RuntimeError, match="filesystem paths are forbidden"):
        _catalog_id({"catalog_id": "/tmp/mission.yaml"})


def test_selection_evidence_requires_exact_catalog_specification_and_tree_ids():
    valid = FakeCatalogService().select(catalog_id="inspection-production", use_default=False)
    _validate_selection_evidence(valid)
    for field in (
        "active_catalog_hash",
        "active_entry_hash",
        "active_specification_asset_id",
    ):
        malformed = dict(valid)
        malformed[field] = ""
        with pytest.raises(RuntimeError, match=field):
            _validate_selection_evidence(malformed)
    malformed = dict(valid)
    malformed["active_behavior_tree_asset_ids"] = []
    with pytest.raises(RuntimeError, match="behavior-tree asset identities"):
        _validate_selection_evidence(malformed)


class _SpecificationCatalog:
    """A catalog service serving resolved mode entries of installed missions."""

    def __init__(self, modes, *, entry_hash="sha256:" + "1" * 64, error=None):
        self.modes = modes
        self.entry_hash = entry_hash
        self.error = error
        self.reads = 0

    def catalog(self, *, include_incompatible):
        assert include_incompatible is False
        self.reads += 1
        if self.error is not None:
            raise self.error
        return {
            "schema": "iii.mission-catalog/v1",
            "entries": [
                {
                    "id": "opti-track-cycle",
                    "entry_hash": self.entry_hash,
                    "specification": {"executor_owned_mode": "ot_cycle_takeoff", "entries": self.modes},
                }
            ],
        }


def _selected(entry_hash="sha256:" + "1" * 64, catalog_id="opti-track-cycle"):
    return SimpleNamespace(catalog_id=catalog_id, entry_hash=entry_hash)


OPTI_TRACK_CYCLE_MODES = [
    {"key": "ot_cycle_takeoff", "mode_name": "OT Takeoff", "allow_activate_when_disarmed": True},
    {"key": "ot_cycle_shuttle", "mode_name": "OT Shuttle", "allow_activate_when_disarmed": False},
    {"key": "ot_cycle_land", "mode_name": "OT Land"},
]


def test_disarmed_activation_follows_the_selected_entry_specification_and_is_read_once():
    from iii_drone_runtime.api.mission_catalog import MissionModeActivationPolicy

    service = _SpecificationCatalog(OPTI_TRACK_CYCLE_MODES)
    policy = MissionModeActivationPolicy(service=service)

    assert policy.allows_disarmed_activation(_selected(), "ot_cycle_takeoff") is True
    assert policy.allows_disarmed_activation(_selected(), "ot_cycle_shuttle") is False
    assert policy.allows_disarmed_activation(_selected(), "ot_cycle_land") is False
    assert policy.allows_disarmed_activation(_selected(), "ot_hover") is False
    assert service.reads == 1


@pytest.mark.parametrize(
    "specification, modes",
    [
        # The executor reports another installed entry than the catalog has.
        (_selected(entry_hash="sha256:" + "2" * 64), OPTI_TRACK_CYCLE_MODES),
        (_selected(catalog_id="other-mission"), OPTI_TRACK_CYCLE_MODES),
        (SimpleNamespace(catalog_id=None, entry_hash=None), OPTI_TRACK_CYCLE_MODES),
        # Only a literal true allows it.
        (_selected(), [{"key": "ot_cycle_takeoff", "allow_activate_when_disarmed": "true"}]),
        (_selected(), "not a list"),
    ],
)
def test_disarmed_activation_fails_closed(specification, modes):
    from iii_drone_runtime.api.mission_catalog import MissionModeActivationPolicy

    policy = MissionModeActivationPolicy(service=_SpecificationCatalog(modes))

    assert policy.allows_disarmed_activation(specification, "ot_cycle_takeoff") is False


def test_unreadable_catalog_fails_closed_and_is_retried_only_after_a_while():
    from iii_drone_runtime.api.mission_catalog import MissionModeActivationPolicy

    now = [0.0]
    service = _SpecificationCatalog(OPTI_TRACK_CYCLE_MODES, error=RuntimeError("mission catalog service is unavailable"))
    policy = MissionModeActivationPolicy(service=service, retry_seconds=30.0, clock=lambda: now[0])

    assert policy.allows_disarmed_activation(_selected(), "ot_cycle_takeoff") is False
    now[0] = 10.0
    assert policy.allows_disarmed_activation(_selected(), "ot_cycle_takeoff") is False
    assert service.reads == 1
    service.error = None
    now[0] = 31.0
    assert policy.allows_disarmed_activation(_selected(), "ot_cycle_takeoff") is True
    assert service.reads == 2


def _health_with_a_recovering_camera():
    from iii_drone_runtime.api.supervision_health import SupervisionHealthCache

    cache = SupervisionHealthCache()
    cache.handle_message(SimpleNamespace(
        subsystems=[
            SimpleNamespace(subsystem_id="cable_camera", ready=False, reason=(
                "recovering: topic /sensor/cable_camera/image_raw silent 3.4 s (limit 2 s), pid 9 alive; "
                "automatic recovery attempt 2 of 5 in 4 s")),
            SimpleNamespace(subsystem_id="hough_transformer", ready=True, reason=""),
            SimpleNamespace(subsystem_id="charger_gripper", ready=False, reason="process is not alive"),
        ],
    ))
    return cache


def test_a_selection_refused_for_a_capability_names_supervisions_reason():
    # 2026-12-08: selection was refused while the camera was silently down.
    handlers, service, events = _handlers(profile="sim")
    refusal = ("mission inspection-production needs perception, which is not active "
               "(cable_camera_manager: inactive); see `iii system status`")

    def refuse(*, catalog_id, use_default):
        raise RuntimeError(refusal)

    service.select = refuse
    handlers.capability_reasons = _health_with_a_recovering_camera().capability_reasons_in

    response = handlers.handle(_request(CommandId.MISSION_CATALOG_SELECT.value, {"catalog_id": "inspection-production"}))

    assert response.accepted is False
    assert response.message == (
        refusal + "; supervision: cable_camera: recovering: topic /sensor/cable_camera/image_raw silent 3.4 s "
        "(limit 2 s), pid 9 alive; automatic recovery attempt 2 of 5 in 4 s"
    )
    # Only the capability the refusal names: the gripper (payload) is not in it.
    assert "charger_gripper" not in response.message
    assert response.message in events.recent()[-1].message


def test_reads_right_after_a_select_show_it_before_the_status_message_arrives():
    # W7 final 5.5: the select reply and the executor\x27s /mission/status message
    # reach the API separately; a read right after a successful select still
    # named the earlier mission. The status feed here is delayed on purpose.
    from datetime import datetime, timedelta, timezone

    from iii_drone_runtime.api.mission_status import MissionStatusCache

    now = [datetime(2026, 12, 10, 21, 12, 51, tzinfo=timezone.utc)]
    cache = MissionStatusCache(clock=lambda: now[0])
    cache.set_system_running(True)

    def status(catalog_id, entry):
        return SimpleNamespace(
            active_catalog_id=catalog_id, catalog_hash="sha256:" + "c" * 64,
            active_entry_hash="sha256:" + entry * 64, active_specification_asset_id="sha256:" + "e" * 64,
            active_behavior_tree_asset_ids=["sha256:" + "f" * 64], mission_active=False,
            mission_state_label="idle", modes=[], required_modes_registered=True)

    cache.handle_message(status("powerline-approach-experimental", "1"))
    handlers, service, _ = _handlers(profile="sim")
    handlers.on_selected = cache.note_selection
    assert handlers.handle(
        _request(CommandId.MISSION_CATALOG_SELECT.value, {"catalog_id": "field-hover"})
    ).accepted is True

    # No status message yet: the read shows the selection the executor confirmed.
    state = cache.state()
    assert state.active_spec_id == "field-hover"
    assert state.specification.entry_hash == "sha256:" + "d" * 64
    assert state.latest["active_catalog_id"] == "field-hover"

    # A late message from before the select does not take it back.
    now[0] += timedelta(milliseconds=400)
    cache.handle_message(status("powerline-approach-experimental", "1"))
    assert cache.state().active_spec_id == "field-hover"

    # The executor\x27s message confirms it; from then on the messages stand.
    now[0] += timedelta(milliseconds=400)
    cache.handle_message(status("field-hover", "d"))
    assert cache.state().active_spec_id == "field-hover"
    now[0] += timedelta(milliseconds=100)
    cache.handle_message(status("inspection-production", "9"))
    assert cache.state().active_spec_id == "inspection-production"


def test_an_unconfirmed_selection_yields_to_the_status_after_a_while():
    from datetime import datetime, timedelta, timezone

    from iii_drone_runtime.api.mission_status import SELECTION_CONFIRM_WITHIN, MissionStatusCache

    now = [datetime(2026, 12, 10, tzinfo=timezone.utc)]
    cache = MissionStatusCache(clock=lambda: now[0])
    message = SimpleNamespace(active_catalog_id="field-hover", catalog_hash="", active_entry_hash="",
                              active_specification_asset_id="", active_behavior_tree_asset_ids=[],
                              modes=[], mission_state_label="idle")
    cache.handle_message(message)
    cache.note_selection({"active_catalog_id": "reach-charge-leave-experimental"})
    assert cache.state().active_spec_id == "reach-charge-leave-experimental"
    now[0] += SELECTION_CONFIRM_WITHIN + timedelta(milliseconds=1)
    cache.handle_message(message)
    assert cache.state().active_spec_id == "field-hover"

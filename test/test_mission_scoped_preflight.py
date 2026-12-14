"""Activation gates follow the selected mission's required capabilities.

The flight-basics missions (field-*) require no payload, perception or
overview: on real and sim their activation does not wait on overview,
pylon, inspection-start, perception or payload evidence, and a mode whose
specification takes off by itself starts from a disarmed, landed aircraft.
The inspection and cable missions keep every gate and start airborne.
"""

import pytest

from test_opti_track_profile import (
    ENTRY_HASH,
    GROUND_START_REJECTION,
    _activate,
    _Catalog,
    _client,
    _Mission,
    _mission,
    _ModeAdapter,
    _on_ground,
    _ready_vision,
    _Vehicle,
)

FIELD_AND_INSPECTION = {
    "field-cycle": {"field_cycle_takeoff": True, "field_cycle_shuttle": False, "field_cycle_land": False},
    "field-hover": {"field_hover": False},
    "inspection-production": {"inspection_demo": False, "reach_cable": True, "cable_charging": True},
}
REQUIRED = {
    "field-cycle": [],
    "field-hover": [],
    "inspection-production": ["payload", "perception", "overview"],
}
CAPABILITY_ITEMS = ("perception", "powerline", "pylons", "start_geometry", "payload")


def _selected(catalog_id):
    mission = _Mission(catalog_id=catalog_id, mode_keys=tuple(FIELD_AND_INSPECTION[catalog_id]))
    mission.mission.latest["required_capabilities"] = REQUIRED[catalog_id]
    mission.mission.specification.entry_hash = ENTRY_HASH
    return mission


def _items(client):
    return {item["key"]: item for item in client.get("/mission/status").json()["preflight"]["items"]}


@pytest.mark.parametrize("profile", ["real", "sim"])
def test_a_flight_basics_mission_does_not_wait_on_inspection_evidence(profile):
    items = _items(_client(profile=profile, mission=_selected("field-hover"), catalog=_Catalog(FIELD_AND_INSPECTION)))
    for key in CAPABILITY_ITEMS:
        assert items[key]["hard_gate"] is False, key
        assert "the selected mission does not require" in items[key]["detail"]


@pytest.mark.parametrize("profile", ["real", "sim"])
def test_the_inspection_mission_keeps_its_inspection_gates(profile):
    items = _items(_client(profile=profile, mission=_selected("inspection-production"),
                           catalog=_Catalog(FIELD_AND_INSPECTION)))
    for key in CAPABILITY_ITEMS:
        assert items[key]["hard_gate"] is True, key


@pytest.mark.parametrize("profile", ["real", "sim"])
def test_field_cycle_starts_on_the_ground_where_its_specification_allows(profile):
    modes = _ModeAdapter()
    client = _client(profile=profile, vehicle=_on_ground(), mission=_selected("field-cycle"),
                     catalog=_Catalog(FIELD_AND_INSPECTION), mode_adapter=modes)

    items = _items(client)
    response = _activate(client, "field_cycle_takeoff")

    assert "air_state" not in items and items["ready_to_arm"]["passed"] is True
    assert "requires the vehicle to be armed" not in (response.get("message") or "")


@pytest.mark.parametrize(("catalog_id", "mode_key"), [("field-hover", "field_hover"),
                                                      ("inspection-production", "reach_cable")])
def test_other_modes_and_capability_missions_still_start_airborne_only(catalog_id, mode_key):
    modes = _ModeAdapter()
    client = _client(profile="real", vehicle=_on_ground(), mission=_selected(catalog_id),
                     catalog=_Catalog(FIELD_AND_INSPECTION), mode_adapter=modes)

    response = _activate(client, mode_key)

    assert response["accepted"] is False
    assert response["message"].startswith(GROUND_START_REJECTION)
    assert modes.requests == []


@pytest.mark.parametrize("profile", ["real", "sim"])
def test_px4_arming_checks_gate_only_an_aircraft_on_the_ground(profile):
    airborne = _items(_client(profile=profile, vehicle=_Vehicle(_ready_vision(), arming_checks_passed=False),
                              mission=_selected("field-hover"), catalog=_Catalog(FIELD_AND_INSPECTION)))
    assert airborne["arming_checks"]["passed"] is False
    assert airborne["arming_checks"]["hard_gate"] is False
    assert "gate only a start from the ground" in airborne["arming_checks"]["detail"]

    landed = _items(_client(profile=profile, vehicle=_on_ground(arming_checks_passed=False),
                            mission=_selected("field-hover"), catalog=_Catalog(FIELD_AND_INSPECTION)))
    assert landed["arming_checks"]["hard_gate"] is True


def test_an_airborne_mission_starts_while_a_hold_fails_px4_arming_checks():
    # Just after Custom Operation, in Hold: a hold at the arming authority
    # still fails PX4's arming checks, which gate only arming.
    modes = _ModeAdapter()
    client = _client(vehicle=_Vehicle(_ready_vision(), arming_checks_passed=False),
                     mission=_mission("opti-track-cycle"), mode_adapter=modes)

    response = _activate(client, "ot_cycle_takeoff")

    assert response["accepted"] is True, response
    assert modes.requests


def test_unknown_required_capabilities_keep_every_gate():
    mission = _selected("field-hover")
    del mission.mission.latest["required_capabilities"]
    items = _items(_client(profile="real", mission=mission, catalog=_Catalog(FIELD_AND_INSPECTION)))
    for key in CAPABILITY_ITEMS:
        assert items[key]["hard_gate"] is True, key


def test_stored_overviews_gate_only_a_mission_that_requires_them():
    field = _client(profile="real", mission=_selected("field-hover"), catalog=_Catalog(FIELD_AND_INSPECTION))
    inspection = _client(profile="real", mission=_selected("inspection-production"),
                         catalog=_Catalog(FIELD_AND_INSPECTION))
    assert field.get("/mission/status").json()["latest"]["overview_rejections"] == []
    assert inspection.get("/mission/status").json()["latest"]["overview_rejections"]

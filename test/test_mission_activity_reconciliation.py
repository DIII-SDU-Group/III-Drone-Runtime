"""mission_active follows the executor being in charge, not PX4's nav state."""

from iii_drone_contracts import MissionDomainState

from iii_drone_runtime.api.mission_status import reconcile_mission_activity


def _active():
    return MissionDomainState(latest={"mission_active": True}, mission_state="active")


def test_native_land_and_takeoff_inside_a_mission_keep_it_active():
    for mode in ("land", "takeoff", "hold"):
        state = reconcile_mission_activity(_active(), px4_mode=mode, executor_in_charge=2)
        assert state.latest["mission_active"] is True
        assert state.mission_state == "active"
        assert "reconciled_from_px4_nav_state" not in state.latest


def test_a_switch_to_an_autopilot_mode_ends_the_mission():
    state = reconcile_mission_activity(_active(), px4_mode="hold", executor_in_charge=0)
    assert state.latest["mission_active"] is False
    assert state.latest["reported_mission_active"] is True
    assert state.mission_state == "idle"
    assert state.latest["reconciled_reason"] == "no PX4 mode executor in charge (nav hold)"


def test_the_mission_nav_state_is_trusted():
    state = reconcile_mission_activity(_active(), px4_mode="mission", executor_in_charge=0)
    assert state.latest["mission_active"] is True


def test_without_executor_evidence_the_nav_state_decides():
    state = reconcile_mission_activity(_active(), px4_mode="land", executor_in_charge=None)
    assert state.latest["mission_active"] is False
    assert state.latest["reconciled_reason"] == "PX4 nav state land"
    unknown = reconcile_mission_activity(_active(), px4_mode="", executor_in_charge=None)
    assert unknown.latest["mission_active"] is True


def test_an_inactive_mission_is_never_made_active():
    idle = MissionDomainState(latest={"mission_active": False}, mission_state="ready")
    state = reconcile_mission_activity(idle, px4_mode="mission", executor_in_charge=3)
    assert state.latest["mission_active"] is False and state.mission_state == "ready"

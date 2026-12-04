"""The cable hold in the Runtime API (api.cable_hold) and the gripper's Open
check and states (api.payload): nothing stops, restarts or reboots onboard
software while the aircraft may hang on the cable, for every profile."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
from types import SimpleNamespace
import uuid

import pytest
from fastapi.testclient import TestClient

from iii_drone_contracts import CommandId
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.cable_hold import CABLE_HOLD_CODE, RuntimeCableHold
from iii_drone_runtime.api.configuration import ConfigurationPermissionGate
from iii_drone_runtime.api.flight_commands import DroneAwarenessCache
from iii_drone_runtime.api.mission_status import MissionStatusCache
from iii_drone_runtime.api.payload import (
    GRIPPER_STATE_LABELS,
    PayloadCommandHandlers,
    PayloadPermission,
    PayloadStatusCache,
    RosGripperServiceAdapter,
    gripper_open_precheck,
    gripper_state,
)
from iii_drone_runtime.api import payload as payload_module
from iii_drone_runtime.api.px4_reboot import Px4Reboot
from iii_drone_runtime.api.runtime_commands import RUNTIME_MUTATING_COMMANDS
from iii_drone_runtime.api.safety import CABLE_HOLD_GATED_COMMANDS, RuntimeMutationGate, VehicleSafetyState
from iii_drone_runtime.api.system_adapter import RuntimeSystemAdapter
from iii_drone_supervision.cable_hold import CableHoldInputs, NEVER_OVERRIDDEN

from test_flight_data_monitor import _vehicle
from test_runtime_commands import _FakeDaemonClient

PROFILES = ("sim", "hil", "real", "opti_track")
SAFE = VehicleSafetyState(known=True, fresh=True, armed=False, in_air=False)
ARMED_IN_FLIGHT = VehicleSafetyState(known=True, fresh=True, armed=True, in_air=True)
HOLD = "Cable hold: the gripper reports CLOSED (latched): " + NEVER_OVERRIDDEN
LIFECYCLE_HELD = sorted(CABLE_HOLD_GATED_COMMANDS & RUNTIME_MUTATING_COMMANDS)
LIFECYCLE_ALLOWED = sorted(RUNTIME_MUTATING_COMMANDS - CABLE_HOLD_GATED_COMMANDS)


class Clock:
    def __init__(self):
        self.now = datetime(2026, 12, 4, 10, 0, tzinfo=timezone.utc)

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += timedelta(seconds=seconds)


# -- the gated commands ---------------------------------------------------------------------


def test_every_command_that_stops_restarts_or_reboots_is_gated_and_boot_and_start_are_not():
    assert set(LIFECYCLE_HELD) == {
        "runtime.stop", "runtime.restart", "runtime.parameter_cold_restart", "runtime.shutdown",
        "runtime.service.start", "runtime.service.stop", "runtime.service.restart",
    }
    assert set(LIFECYCLE_ALLOWED) == {"runtime.boot", "runtime.system_start", "runtime.start"}
    assert {"px4.reboot", "px4.parameter_baseline.apply", "runtime.daemon.restart"} <= CABLE_HOLD_GATED_COMMANDS
    assert {CommandId(value) for value in LIFECYCLE_HELD}  # all are real command ids


@pytest.mark.parametrize("profile", [*PROFILES, None])
@pytest.mark.parametrize("command_id", sorted(CABLE_HOLD_GATED_COMMANDS))
def test_the_gate_refuses_every_gated_command_on_every_profile_even_disarmed(profile, command_id):
    gate = RuntimeMutationGate(SAFE, profile=profile, cable_hold_provider=lambda: HOLD)
    assert gate.rejection_reason(command_id) == HOLD
    assert gate.cable_hold_reason(command_id) == HOLD


@pytest.mark.parametrize("profile", PROFILES)
@pytest.mark.parametrize("command_id", [*LIFECYCLE_ALLOWED, "opti_track.calibration.start"])
def test_the_hold_never_refuses_what_stops_nothing(profile, command_id):
    gate = RuntimeMutationGate(SAFE, profile=profile, cable_hold_provider=lambda: HOLD)
    assert gate.cable_hold_reason(command_id) is None
    assert gate.rejection_reason(command_id) is None


@pytest.mark.parametrize("profile", ["real", "opti_track"])
def test_the_vehicle_part_keeps_its_profile_rules(profile):
    unknown = VehicleSafetyState(known=False, fresh=False, reason="vehicle state unknown")
    gate = RuntimeMutationGate(unknown, profile=profile, cable_hold_provider=lambda: None)
    assert gate.rejection_reason("runtime.stop") == "vehicle state unknown"
    virtual = RuntimeMutationGate(unknown, profile="sim", cable_hold_provider=lambda: None)
    assert virtual.rejection_reason("runtime.stop") is None
    off = RuntimeMutationGate(unknown, profile="bench", cable_hold_provider=lambda: None, vehicle_gate=False)
    assert off.rejection_reason("runtime.stop") is None
    # The hold outranks an armed aircraft's own reason.
    armed = RuntimeMutationGate(ARMED_IN_FLIGHT, profile=profile, cable_hold_provider=lambda: HOLD)
    assert armed.rejection_reason("runtime.stop") == HOLD


# -- the evidence -----------------------------------------------------------------------------


def _awareness(location=3, *, now=None):
    cache = DroneAwarenessCache()
    cache.handle_message(SimpleNamespace(drone_location=location, on_cable_id=1, ground_altitude_estimate=0.0),
                         now=now)
    return cache


def _mode(key, *, active=False, tree_running=False):
    return SimpleNamespace(mode_key=key, display_name=key, mode_id=1, mode_id_valid=False, registered=True,
                           active=active, tree_running=tree_running, tree_finished=False, tree_success=False,
                           degraded=False, degraded_reason="")


def _mission_message(modes=(), *, active=False):
    return SimpleNamespace(
        active_catalog_id="cable-inspection", catalog_hash="sha256:" + "a" * 64, active_entry_hash="sha256:" + "b" * 64,
        default_catalog_id="cable-inspection", configuration_profile="sim", classification="production",
        compatible_profiles=["real", "sim"], temporary_override=False, experimental=False, experimental_warning="",
        catalog_ready=True, catalog_error="", mission_active=active, mission_state_label="active" if active else "ready",
        required_modes=[], registered_modes=[], owned_mode="", control_owner="", ready=True, degraded=False,
        degraded_reasons=[], required_modes_registered=True, modes=list(modes),
    )


def _mission(modes=(), *, clock=None, active=False):
    cache = MissionStatusCache(clock=clock) if clock is not None else MissionStatusCache()
    cache.handle_message(_mission_message(modes, active=active))
    return cache


def _payload(status=None, *, clock=None):
    cache = PayloadStatusCache(clock=clock) if clock is not None else PayloadStatusCache()
    if status is not None:
        cache.handle_gripper_status(SimpleNamespace(gripper_status=status))
    return cache


def _hold(*, payload=None, awareness=None, mission=None):
    payload = payload or _payload()
    awareness = awareness or DroneAwarenessCache()
    mission = mission or MissionStatusCache()
    return RuntimeCableHold(gripper_reading=payload.gripper_reading, awareness_state=awareness.state,
                            mission_mode=mission.active_mode_key)


def test_the_runtime_reads_each_piece_of_evidence_from_its_caches():
    assert _hold().reason() is None
    assert _hold().inputs() == CableHoldInputs()
    closed = _hold(payload=_payload(1)).reason()
    assert closed.startswith("Cable hold: the gripper reports CLOSED (latched)")
    assert _hold(payload=_payload(0)).reason() is None
    assert "Core reports the aircraft on the cable" in _hold(awareness=_awareness(3)).reason()
    assert _hold(awareness=_awareness(2)).reason() is None
    mission = _mission([_mode("inspection_demo", active=True), _mode("leave_cable", tree_running=True)])
    assert mission.active_mode_key() == "leave_cable"
    assert "the cable mission mode leave_cable is active" in _hold(mission=mission).reason()
    assert _hold(mission=_mission([_mode("inspection_demo", active=True)])).reason() is None


def test_stale_evidence_holds_nothing():
    clock = Clock()
    payload = _payload(1, clock=clock)
    clock.advance(2.6)
    assert payload.gripper_reading() == (1, pytest.approx(2.6))
    assert _hold(payload=payload).reason() is None
    stale_awareness = _awareness(3, now=datetime.now(timezone.utc) - timedelta(seconds=5))
    assert _hold(awareness=stale_awareness).inputs().on_cable is None
    assert _hold(awareness=stale_awareness).reason() is None
    mission_clock = Clock()
    mission = _mission([_mode("cable_charging", active=True)], clock=mission_clock)
    assert mission.active_mode_key() == "cable_charging"
    mission_clock.advance(3)
    assert mission.active_mode_key() is None


def test_a_hold_reading_that_fails_holds():
    def broken():
        raise RuntimeError("cache broken")

    hold = RuntimeCableHold(gripper_reading=broken, awareness_state=lambda: None, mission_mode=lambda: None)
    assert hold.reason().startswith("Cable hold: the Runtime API could not read the cable hold (cache broken)")
    described = hold.describe()
    assert described["held"] is True and described["available"] is False and described["code"] == CABLE_HOLD_CODE


# -- the API ----------------------------------------------------------------------------------


class Systemd:
    def __init__(self):
        self.calls = []

    def is_active(self, service):
        return True

    def start(self, service):
        self.calls.append(("start", service))

    def restart(self, service):
        self.calls.append(("restart", service))


class Daemon(_FakeDaemonClient):
    """The daemon client with the flight controller reboot."""

    def px4_reboot(self, *, force=False, check=False):
        self.calls.append(("px4_reboot", force, check))
        reply = {"refusals": [], "blocking": [], "iii_running": [], "px4_reboot": {"active": False, "state": "idle"}}
        if check:
            return {"ok": True, "result": {"allowed": True, **reply}}
        return {"ok": True, "result": {"allowed": True, **reply, "px4_reboot": {"active": True, "state": "sending", "id": 1}}}

    def px4_reboot_status(self):
        return {"active": False, "state": "idle", "id": None}


class Baseline:
    def __init__(self):
        self.applied = 0

    def apply(self):
        self.applied += 1
        return {"changed": [], "rebooted": True, "matches": True}

    def state(self):
        return {"matches": True}

    def rejection_reason(self):
        return None

    def applying(self):
        return False


class Gripper:
    def __init__(self, reply=None):
        self.commands = []
        self.reply = reply or {"success": True, "response_code": 0, "message": ""}

    def command(self, command):
        self.commands.append(command)
        return {**self.reply, "service_name": "/payload/charger_gripper/gripper_command"}


def _app(profile="sim", *, gripper_status=None, on_cable=None, mode=None, vehicle=None, gripper=None, daemon=None,
         systemd=None, baseline=None, clock=None):
    daemon = daemon or Daemon()
    systemd = systemd or Systemd()
    payload = _payload(gripper_status, clock=clock)
    awareness = _awareness(3 if on_cable else 2) if on_cable is not None else DroneAwarenessCache()
    mission = _mission([_mode(mode, active=True)]) if mode else MissionStatusCache()
    vehicle = vehicle or _vehicle()
    client = TestClient(create_app(
        settings=RuntimeApiSettings(runtime_id="t", runtime_name="T", profile=profile),
        system_adapter=RuntimeSystemAdapter(daemon_client=daemon, systemd=systemd),
        payload_status=payload,
        drone_awareness=awareness,
        mission_status=mission,
        gripper_service=gripper or Gripper(),
        px4_parameter_baseline=baseline,
        px4_state_provider=SimpleNamespace(state=lambda: vehicle, dangerous_command_rejection_reason=lambda: None),
    ))
    client.daemon, client.systemd, client.payload = daemon, systemd, payload
    return client


def _command(client, command_id, parameters=None):
    # A request id is answered once: every call gets its own.
    return client.post("/commands/actions/start", json={
        "request_id": f"r-{command_id}-{uuid.uuid4()}", "command_id": command_id, "parameters": parameters or {},
    }).json()


PARAMETERS = {
    "runtime.stop": {"cleanup": True, "select_nodes": [], "include_dependencies": False},
    "runtime.restart": {"cold": True, "select_nodes": ["charger_gripper"], "include_dependencies": True},
    "runtime.shutdown": {"select_nodes": [], "include_dependencies": False},
    "runtime.service.start": {"service_id": "micro_ros_agent"},
    "runtime.service.stop": {"service_id": "micro_ros_agent"},
    "runtime.service.restart": {"service_id": "micro_ros_agent"},
}
EVIDENCE = {
    "gripper closed": {"gripper_status": 1},
    "on the cable": {"on_cable": True},
    "cable mode": {"mode": "cable_charging"},
}


@pytest.mark.parametrize("profile", PROFILES)
@pytest.mark.parametrize("evidence", sorted(EVIDENCE))
@pytest.mark.parametrize("command_id", LIFECYCLE_HELD)
def test_every_runtime_lifecycle_command_that_stops_is_refused_while_held(profile, evidence, command_id):
    client = _app(profile, **EVIDENCE[evidence])
    response = _command(client, command_id, PARAMETERS.get(command_id))
    assert response["accepted"] is False
    assert response["message"].startswith("Cable hold:") and "--force does not override this" in response["message"]
    assert not [call for call in client.daemon.calls if call[0] not in ("status", "runtime_status")]


@pytest.mark.parametrize("profile", PROFILES)
@pytest.mark.parametrize("command_id", ["runtime.boot", "runtime.start"])
def test_boot_and_start_go_while_held(profile, command_id):
    client = _app(profile, gripper_status=1)
    response = _command(client, command_id, {"profile": profile} if command_id == "runtime.boot" else None)
    assert not str(response.get("message") or "").startswith("Cable hold")


@pytest.mark.parametrize("command_id", sorted(PARAMETERS))
def test_once_the_hold_clears_the_commands_run(command_id):
    clock = Clock()
    client = _app("sim", gripper_status=1, clock=clock)
    assert _command(client, command_id, PARAMETERS[command_id])["accepted"] is False
    # The CLOSED frame goes stale (the gripper is unknown): no evidence, no hold.
    clock.advance(3.0)
    assert _command(client, command_id, PARAMETERS[command_id])["accepted"] is True
    client.payload.handle_gripper_status(SimpleNamespace(gripper_status=0))
    assert _command(client, command_id, PARAMETERS[command_id])["accepted"] is True


def test_the_cli_reads_the_hold_on_its_own_and_with_the_vehicle():
    client = _app("real", gripper_status=1, on_cable=True)
    hold = client.get("/cli/cable-hold").json()
    assert hold["code"] == CABLE_HOLD_CODE and hold["held"] is True and hold["available"] is True
    assert hold["source"] == "runtime_api" and hold["gripper_known_open"] is False and hold["gripper_closed"] is True
    assert hold["inputs"]["gripper_status"] == 1 and hold["inputs"]["on_cable"] is True
    assert "the gripper reports CLOSED (latched); Core reports the aircraft on the cable" in hold["reason"]
    assert hold["resolve"]
    vehicle = client.get("/cli/vehicle/status").json()
    assert vehicle["latest"]["cable_hold"]["held"] is True
    assert "/cli/cable-hold" in client.get("/openapi.json").json()["paths"]

    clear = _app("real", gripper_status=0).get("/cli/cable-hold").json()
    assert clear["held"] is False and clear["reason"] is None and clear["gripper_known_open"] is True
    unknown = _app("real").get("/cli/cable-hold").json()
    assert unknown["held"] is False and unknown["gripper_known_open"] is False
    assert unknown["inputs"]["gripper_status_label"] == "unknown"


@pytest.mark.parametrize("profile", PROFILES)
@pytest.mark.parametrize("force", [False, True])
def test_the_flight_controller_never_reboots_on_the_cable(profile, force):
    client = _app(profile, on_cable=True)
    state = client.get("/cli/px4/reboot").json()
    assert state["allowed"] is False and state["blocking"][0] == CABLE_HOLD_CODE
    hold = state["refusals"][0]
    assert hold["code"] == CABLE_HOLD_CODE and hold["overridable"] is False and hold["resolve"]
    reply = client.post("/cli/px4/reboot", json={"force": force}).json()
    assert reply["accepted"] is False and reply["message"].startswith("Cable hold:")
    assert ("px4_reboot", force, False) not in client.daemon.calls


def test_the_flight_controller_reboots_without_the_hold():
    client = _app("sim", gripper_status=0)
    assert client.post("/cli/px4/reboot", json={}).json()["accepted"] is True


def test_the_px4_reboot_hold_is_never_overridden_beside_an_unread_vehicle():
    daemon = Daemon()
    reboot = Px4Reboot(daemon=daemon, vehicle_reason=lambda: "vehicle state unknown", sleep=lambda _s: None,
                       cable_hold=lambda: HOLD, cable_hold_resolve="leave the cable")
    reply = reboot.request(force=True)
    assert reply["accepted"] is False and reply["blocking"] == [CABLE_HOLD_CODE]
    assert reply["refusals"][0] == {"code": CABLE_HOLD_CODE, "reason": HOLD, "resolve": "leave the cable",
                                    "overridable": False}
    assert ("px4_reboot", True, False) not in daemon.calls
    outcome = reboot.reboot_and_wait()
    assert outcome["rebooted"] is False and outcome["refused"] is True and outcome["reason"].startswith(HOLD)

    def broken():
        raise RuntimeError("broken")

    failing = Px4Reboot(daemon=daemon, vehicle_reason=lambda: None, sleep=lambda _s: None, cable_hold=broken)
    assert failing.request()["blocking"] == [CABLE_HOLD_CODE]


@pytest.mark.parametrize("profile", PROFILES)
def test_the_px4_parameter_baseline_apply_is_refused_on_the_cable(profile):
    baseline = Baseline()
    client = _app(profile, gripper_status=1, baseline=baseline)
    reply = client.post("/cli/px4/parameter-baseline/apply").json()
    assert reply["accepted"] is False and reply["message"].startswith("Cable hold:")
    assert baseline.applied == 0
    clear = _app(profile, gripper_status=0, baseline=Baseline())
    assert clear.post("/cli/px4/parameter-baseline/apply").json()["accepted"] is True


@pytest.mark.parametrize("profile", PROFILES)
def test_a_daemon_restart_is_refused_on_the_cable_and_a_start_is_not(profile):
    client = _app(profile, mode="reach_cable")
    restart = client.post("/runtime/daemon/restart")
    assert restart.status_code == 409 and restart.json()["detail"].startswith("Cable hold:")
    assert ("restart", "iii-system-daemon.service") not in client.systemd.calls
    start = client.post("/runtime/daemon/start")
    assert start.status_code == 200 and ("start", "iii-system-daemon.service") in client.systemd.calls
    clear = _app(profile)
    assert clear.post("/runtime/daemon/restart").status_code == 200
    assert ("restart", "iii-system-daemon.service") in clear.systemd.calls


@pytest.mark.parametrize("profile", PROFILES)
def test_constant_parameters_are_refused_on_the_cable_live_ones_are_not(profile):
    vehicle = _vehicle()
    idle = SimpleNamespace(latest={}, mission_state="idle", active_operation_id=None)
    gate = ConfigurationPermissionGate(
        mission_state_provider=lambda: idle, operation_state_provider=lambda: idle,
        vehicle_state_provider=lambda: vehicle, profile=profile, cable_hold_provider=lambda: HOLD,
    )
    constant = gate.mutating_permission(constant=True)
    assert constant.allowed is False
    assert constant.reasons == [f"constant parameters need a cold restart, which is refused: {HOLD}"]
    assert gate.mutating_permission().allowed is True
    gate.cable_hold_provider = lambda: None
    assert gate.mutating_permission(constant=True).allowed is True


# -- the gripper's states ------------------------------------------------------------------------


@pytest.mark.parametrize("board, commanded, expected", [
    ("open", "close", "armed"),
    ("closed", "close", "closed"),
    ("closed", "unknown", "closed"),
    ("open", "open", "open"),
    ("open", "unknown", "open"),
    ("closed", "open", "opening"),
    ("unknown", "open", "unknown"),
    ("unknown", "close", "unknown"),
    ("unknown", "unknown", "unknown"),
])
def test_the_gripper_state_combines_the_board_and_the_command(board, commanded, expected):
    assert gripper_state(board, commanded) == expected


def _commanded(command, reason=""):
    return SimpleNamespace(command=command, last_refusal_reason=reason, board_status=255, board_frame_age_s=-1.0)


@pytest.mark.parametrize("command, board, state, label", [
    (2, 0, "armed", "Armed (waiting for cable)"),
    (2, 1, "closed", "Closed (latched)"),
    (1, 0, "open", "Open"),
    (1, 1, "opening", "Opening (board still reports CLOSED)"),
    (1, None, "unknown", "Unknown"),
])
def test_the_payload_state_reports_the_five_gripper_states(command, board, state, label):
    clock = Clock()
    cache = _payload(board, clock=clock)
    cache.handle_gripper_commanded(_commanded(command))
    latest = cache.state().latest
    assert latest["gripper_state"] == state and latest["gripper_state_label"] == label
    assert GRIPPER_STATE_LABELS[state] == label


def test_the_payload_latest_keys_are_what_the_gui_reads():
    clock = Clock()
    cache = _payload(0, clock=clock)
    cache.open_precheck_provider = lambda: None
    cache.cable_hold_provider = lambda: None
    cache.handle_gripper_commanded(_commanded(2, "Open refused: the gripper reports CLOSED"))
    clock.advance(0.5)
    state = cache.state(permission=PayloadPermission(True, []))
    latest = state.latest
    assert {
        "gripper_status_age_s", "gripper_commanded", "gripper_commanded_age_s", "gripper_state",
        "gripper_state_label", "gripper_last_refusal_reason", "gripper_open_precheck", "cable_hold_reason",
        "gripper_status", "gripper_status_label", "battery_voltage", "charging_power", "charger_operating_mode",
        "charger_operating_mode_label", "charger_status", "charger_status_label", "permissions",
    } == set(latest)
    assert latest["gripper_status"] == 0 and latest["gripper_status_label"] == "open"
    assert latest["gripper_status_age_s"] == 0.5
    assert latest["gripper_commanded"] == "close" and latest["gripper_commanded_age_s"] == 0.5
    assert latest["gripper_state"] == "armed"
    assert latest["gripper_last_refusal_reason"] == "Open refused: the gripper reports CLOSED"
    assert latest["gripper_open_precheck"] is None and latest["cable_hold_reason"] is None
    assert state.gripper_status == "open" and state.freshness == "fresh"


def test_a_stale_board_frame_is_unknown_and_the_domain_stale():
    clock = Clock()
    cache = _payload(1, clock=clock)
    cache.handle_gripper_commanded(_commanded(2))
    clock.advance(2.5)
    assert cache.state().latest["gripper_status_label"] == "closed" and cache.state().freshness == "fresh"
    clock.advance(0.1)
    state = cache.state()
    assert state.gripper_status == "unknown" and state.latest["gripper_status"] is None
    assert state.latest["gripper_state"] == "unknown" and state.latest["gripper_state_label"] == "Unknown"
    assert state.freshness == "stale" and "2.6 s old" in state.degraded_reason
    # The command's last value stays with its age; a stale one no longer says "armed".
    assert state.latest["gripper_commanded"] == "close" and state.latest["gripper_commanded_age_s"] == 2.6
    cache.handle_gripper_status(SimpleNamespace(gripper_status=0))
    assert cache.state().latest["gripper_state"] == "open"


def test_a_domain_without_a_gripper_frame_is_unknown():
    cache = PayloadStatusCache()
    state = cache.state()
    assert state.freshness == "unknown" and state.source_availability == "unavailable"
    cache.handle_charging_power(SimpleNamespace(data=20.0))
    state = cache.state()
    assert state.freshness == "unknown" and state.degraded_reason == "the gripper status has not been received"
    assert state.latest["gripper_commanded"] == "unknown" and state.latest["gripper_commanded_age_s"] is None
    assert state.latest["gripper_last_refusal_reason"] is None


def test_the_payload_state_names_the_open_check_and_the_hold_from_the_api():
    client = _app("real", gripper_status=1)
    latest = client.get("/payload/status", headers=_headers(client)).json()["latest"]
    assert latest["gripper_open_precheck"].startswith("Open refused: the gripper reports CLOSED")
    assert latest["cable_hold_reason"].startswith("Cable hold:")
    clear = _app("real", gripper_status=0)
    latest = clear.get("/payload/status", headers=_headers(clear)).json()["latest"]
    assert latest["gripper_open_precheck"] is None and latest["cable_hold_reason"] is None


def _headers(client):
    token = client.post("/session/login", json={}).json()["session_token"]
    return {"Authorization": f"Bearer {token}"}


# -- Open ---------------------------------------------------------------------------------------


def test_the_open_check_needs_a_fresh_open_board_or_an_aircraft_armed_in_flight():
    closed = CableHoldInputs(gripper_status=1, gripper_status_age_s=0.3)
    open_ = CableHoldInputs(gripper_status=0, gripper_status_age_s=0.3)
    stale_open = CableHoldInputs(gripper_status=0, gripper_status_age_s=9.0)
    assert gripper_open_precheck(open_, SAFE) is None
    assert gripper_open_precheck(closed, ARMED_IN_FLIGHT) is None
    assert gripper_open_precheck(CableHoldInputs(), ARMED_IN_FLIGHT) is None
    assert gripper_open_precheck(closed, SAFE) == (
        "Open refused: the gripper reports CLOSED and the aircraft is not armed in flight. The gripper opens only "
        "in flight with upward thrust (on the bench: iii payload gripper open --bench)."
    )
    assert "the gripper's board status is unknown (no status frame)" in gripper_open_precheck(CableHoldInputs(), SAFE)
    assert "unknown (last frame 9.0 s ago)" in gripper_open_precheck(stale_open, SAFE)
    armed_on_ground = VehicleSafetyState(known=True, fresh=True, armed=True, in_air=False)
    assert "not armed in flight" in gripper_open_precheck(closed, armed_on_ground)
    stale = VehicleSafetyState(known=True, fresh=False, armed=True, in_air=True, reason="vehicle state stale")
    assert "not known to be armed in flight (vehicle state stale)" in gripper_open_precheck(closed, stale)
    degraded = VehicleSafetyState(known=True, fresh=True, armed=True, in_air=True, degraded=True,
                                  reason="sources disagree")
    assert "(sources disagree)" in gripper_open_precheck(closed, degraded)
    assert "vehicle state unknown" in gripper_open_precheck(closed, None)


def _open(client):
    return _command(client, CommandId.PAYLOAD_GRIPPER_OPEN.value)


def _close(client):
    return _command(client, CommandId.PAYLOAD_GRIPPER_CLOSE.value)


@pytest.mark.parametrize("profile", ["sim", "real", "hil"])
@pytest.mark.parametrize("board", [1, None])
def test_open_is_refused_disarmed_with_the_board_closed_or_unknown(profile, board):
    gripper = Gripper()
    client = _app(profile, gripper_status=board, gripper=gripper)
    response = _open(client)
    assert response["accepted"] is False
    assert response["rejection"]["code"] == "forbidden" and response["rejection"]["retryable"] is False
    assert response["message"].startswith("Open refused:") and "--bench" in response["message"]
    assert gripper.commands == []


def test_open_is_refused_on_a_stale_open_frame():
    clock = Clock()
    gripper = Gripper()
    client = _app("real", gripper_status=0, gripper=gripper, clock=clock)
    clock.advance(3.0)
    assert _open(client)["accepted"] is False and gripper.commands == []


def test_open_goes_to_the_node_with_a_fresh_open_board():
    gripper = Gripper()
    client = _app("real", gripper_status=0, gripper=gripper)
    assert _open(client)["accepted"] is True and gripper.commands == ["open"]


def test_open_goes_to_the_node_armed_in_flight_even_with_the_board_closed():
    gripper = Gripper()
    client = _app("real", gripper_status=1, gripper=gripper, vehicle=_vehicle(armed=True, in_air=True))
    assert _open(client)["accepted"] is True and gripper.commands == ["open"]


@pytest.mark.parametrize("board", [0, 1, None])
def test_close_is_never_refused_by_the_open_check(board):
    gripper = Gripper()
    client = _app("real", gripper_status=board, gripper=gripper, on_cable=True)
    assert _close(client)["accepted"] is True and gripper.commands == ["close"]


@pytest.mark.parametrize("code, error, retryable, text", [
    (4, "forbidden", False, "Open refused by the gripper node: PX4 reports landed"),
    (2, "handler_unavailable", True, "Open failed: the gripper node reported an error: board link down"),
    (3, "handler_unavailable", True, "Open failed: the gripper board did not answer in time"),
    (1, "invalid_request", True, "Open failed: the gripper node rejected the command as invalid"),
])
def test_the_nodes_refusal_or_failure_reaches_the_operator_with_its_message(code, error, retryable, text):
    message = {4: "PX4 reports landed", 2: "board link down"}.get(code, "")
    gripper = Gripper({"success": False, "response_code": code, "message": message})
    client = _app("real", gripper_status=0, gripper=gripper)
    response = _open(client)
    assert response["accepted"] is False and gripper.commands == ["open"]
    assert response["rejection"]["code"] == error and response["rejection"]["retryable"] is retryable
    assert response["message"].startswith(text)
    assert response["result"]["gripper"]["response_code"] == code


def test_a_close_the_node_cannot_send_is_an_error_with_its_message():
    gripper = Gripper({"success": False, "response_code": 2, "message": "board link down"})
    response = _close(_app("real", gripper_status=1, gripper=gripper))
    assert response["accepted"] is False
    assert response["message"] == "Close failed: the gripper node reported an error: board link down"


def test_the_mission_rule_still_comes_first_for_both_commands():
    gripper = Gripper()
    handlers = PayloadCommandHandlers(
        status_cache=_payload(0),
        permission_gate=SimpleNamespace(gripper_permission=lambda: PayloadPermission(False, ["in Mission mode"])),
        gripper_service=gripper,
        event_log=SimpleNamespace(record_command_decision=lambda **_: None),
        open_precheck=lambda: None,
    )
    for command_id in (CommandId.PAYLOAD_GRIPPER_OPEN.value, CommandId.PAYLOAD_GRIPPER_CLOSE.value):
        response = handlers.handle(SimpleNamespace(command_id=command_id, request_id="r", client_label=None))
        assert response.accepted is False and response.message == "in Mission mode"
    assert gripper.commands == []


def test_the_ros_adapter_carries_the_nodes_message(monkeypatch):
    class Client:
        def wait_for_service(self, timeout_sec):
            return True

        def call_async(self, request):
            response = SimpleNamespace(gripper_command_response=4, message="board reports CLOSED and PX4 landed")

            class Future:
                def add_done_callback(self, callback):
                    callback(self)

                def exception(self):
                    return None

                def result(self):
                    return response

            return Future()

    monkeypatch.setattr(payload_module, "create_reentrant_client", lambda node, kind, name: Client())
    reply = RosGripperServiceAdapter(node_provider=lambda: object()).command("open")
    assert reply == {"success": False, "response_code": 4, "message": "board reports CLOSED and PX4 landed",
                     "service_name": "/payload/charger_gripper/gripper_command"}


@pytest.mark.parametrize("command_id", sorted(PARAMETERS))
def test_the_remote_cli_path_meets_the_same_gate(command_id):
    # CLI_CONFIGURATION=remote: iii system stop/restart/shutdown/service post /cli/commands.
    client = _app("real", gripper_status=1)
    reply = client.post("/cli/commands", json={
        "request_id": f"cli-{uuid.uuid4()}", "command_id": command_id, "client_label": "remote-cli",
        "parameters": PARAMETERS[command_id],
    }).json()
    assert reply["accepted"] is False and reply["message"].startswith("Cable hold:")
    assert not [call for call in client.daemon.calls if call[0] not in ("status", "runtime_status")]

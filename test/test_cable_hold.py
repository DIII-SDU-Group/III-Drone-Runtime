"""The cable hold in the Runtime API (api.cable_hold): read-only evidence that
the aircraft may hang on the cable, shown on the GUI's Payload page. It refuses
nothing: restarts, reboots and the parameter baseline go ahead while the
aircraft hangs on the cable (the charger/gripper node adopts the board's state
on start-up and never sends OPEN by itself)."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
from types import SimpleNamespace
import uuid

import pytest
from fastapi.testclient import TestClient

from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.cable_hold import (
    CableHoldInputs,
    RuntimeCableHold,
    active_mission_mode,
    cable_hold_reason,
)
from iii_drone_runtime.api.configuration import ConfigurationPermissionGate
from iii_drone_runtime.api.flight_commands import DroneAwarenessCache
from iii_drone_runtime.api.mission_status import MissionStatusCache
from iii_drone_runtime.api.payload import PayloadStatusCache
from iii_drone_runtime.api.px4_reboot import Px4Reboot
from iii_drone_runtime.api.runtime_commands import RUNTIME_MUTATING_COMMANDS
from iii_drone_runtime.api.safety import RuntimeMutationGate, VehicleSafetyState

from arming_fakes import arming_holds as fake_arming_holds
from iii_drone_runtime.api.system_adapter import RuntimeSystemAdapter

from test_flight_data_monitor import _vehicle
from test_runtime_commands import _FakeDaemonClient

PROFILES = ("sim", "hil", "real", "opti_track")
SAFE = VehicleSafetyState(known=True, fresh=True, armed=False, in_air=False)


class Clock:
    def __init__(self):
        self.now = datetime(2026, 12, 4, 10, 0, tzinfo=timezone.utc)

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += timedelta(seconds=seconds)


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
        required_modes=[], registered_modes=[], owned_mode="Mission" if active else "",
        control_owner="mission" if active else "", ready=True, degraded=False,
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
    assert _hold(payload=_payload(1)).reason() == "the gripper reports CLOSED (latched)"
    assert _hold(payload=_payload(0)).reason() is None
    assert _hold(awareness=_awareness(3)).reason() == "Core reports the aircraft on the cable"
    assert _hold(awareness=_awareness(2)).reason() is None
    mission = _mission([_mode("inspection_demo", active=True), _mode("leave_cable", tree_running=True)])
    assert mission.active_mode_key() == "leave_cable"
    assert _hold(mission=mission).reason() == "the cable mission mode leave_cable is active"
    assert _hold(mission=_mission([_mode("inspection_demo", active=True)])).reason() is None
    everything = _hold(payload=_payload(1), awareness=_awareness(3), mission=_mission([_mode("cable_charging",
                                                                                          active=True)]))
    assert everything.reason() == ("the gripper reports CLOSED (latched); Core reports the aircraft on the cable; "
                                   "the cable mission mode cable_charging is active")


def test_stale_evidence_adds_nothing():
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


def test_the_rule_reads_mappings_and_messages_alike():
    assert active_mission_mode([{"mode_key": "reach_cable", "active": True}]) == "reach_cable"
    assert active_mission_mode([]) is None
    assert cable_hold_reason(CableHoldInputs(gripper_status=1, gripper_status_age_s=-1.0)) is None
    assert cable_hold_reason(CableHoldInputs(gripper_status=1, gripper_status_age_s=float("nan"))) is None


def test_a_reading_that_fails_shows_in_the_payload_state_and_refuses_nothing():
    def broken():
        raise RuntimeError("cache broken")

    payload = _payload(1)
    payload.cable_hold_provider = RuntimeCableHold(gripper_reading=broken, awareness_state=lambda: None,
                                                   mission_mode=lambda: None).reason
    assert payload.state().latest["cable_hold_reason"] == "could not be evaluated: cache broken"


# -- nothing is refused on the cable --------------------------------------------------------------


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


def _app(profile="sim", *, gripper_status=None, on_cable=None, mode=None, vehicle=None, daemon=None, systemd=None,
         baseline=None):
    daemon = daemon or Daemon()
    systemd = systemd or Systemd()
    payload = _payload(gripper_status)
    awareness = _awareness(3 if on_cable else 2) if on_cable is not None else DroneAwarenessCache()
    mission = _mission([_mode(mode, active=True)]) if mode else MissionStatusCache()
    vehicle = vehicle or _vehicle()
    client = TestClient(create_app(
        settings=RuntimeApiSettings(runtime_id="t", runtime_name="T", profile=profile),
        system_adapter=RuntimeSystemAdapter(daemon_client=daemon, systemd=systemd),
        payload_status=payload,
        drone_awareness=awareness,
        mission_status=mission,
        px4_parameter_baseline=baseline,
        px4_state_provider=SimpleNamespace(state=lambda: vehicle, dangerous_command_rejection_reason=lambda: None),
        arming_holds=fake_arming_holds(),
    ))
    client.daemon, client.systemd, client.payload = daemon, systemd, payload
    client.awareness, client.mission = awareness, mission
    return client


def _command(client, command_id, parameters=None):
    # A request id is answered once: every call gets its own.
    return client.post("/commands/actions/start", json={
        "request_id": f"r-{command_id}-{uuid.uuid4()}", "command_id": command_id, "parameters": parameters or {},
    }).json()


def _headers(client):
    token = client.post("/session/login", json={}).json()["session_token"]
    return {"Authorization": f"Bearer {token}"}


PARAMETERS = {
    "runtime.stop": {"cleanup": True, "select_nodes": [], "include_dependencies": False},
    "runtime.restart": {"cold": True, "select_nodes": ["charger_gripper"], "include_dependencies": True},
    "runtime.shutdown": {"select_nodes": [], "include_dependencies": False},
    "runtime.service.start": {"service_id": "micro_ros_agent"},
    "runtime.service.stop": {"service_id": "micro_ros_agent"},
    "runtime.service.restart": {"service_id": "micro_ros_agent"},
}
DAEMON_CALL = {
    "runtime.stop": "stop",
    "runtime.restart": "restart",
    "runtime.shutdown": "shutdown",
    "runtime.service.start": "service_start",
    "runtime.service.stop": "service_stop",
    "runtime.service.restart": "service_restart",
}
PERCHED = {"gripper_status": 1, "on_cable": True, "mode": "cable_charging"}


def test_every_runtime_lifecycle_command_is_parametrized_here():
    assert set(PARAMETERS) <= RUNTIME_MUTATING_COMMANDS


@pytest.mark.parametrize("profile", PROFILES)
@pytest.mark.parametrize("command_id", sorted(PARAMETERS))
def test_every_runtime_lifecycle_command_runs_while_perched_on_the_cable(profile, command_id):
    # Disarmed and landed per PX4, gripper CLOSED, Core on the cable, Cable Charging running.
    client = _app(profile, **PERCHED)
    response = _command(client, command_id, PARAMETERS[command_id])
    assert response["accepted"] is True, response
    assert DAEMON_CALL[command_id] in [call[0] for call in client.daemon.calls]


@pytest.mark.parametrize("profile", ["real", "opti_track"])
def test_the_gripper_node_restarts_on_the_cable_even_armed(profile):
    # A selected-node restart (the charger/gripper node on the cable) is an
    # in-flight recovery action: the API passes it to the daemon, which never
    # refuses it (arming audit D1).
    client = _app(profile, **PERCHED, vehicle=_vehicle(armed=True, in_air=True))
    response = _command(client, "runtime.restart", PARAMETERS["runtime.restart"])
    assert response["accepted"] is True and "Cable hold" not in str(response)
    assert "restart" in [call[0] for call in client.daemon.calls]
    gate = RuntimeMutationGate(SAFE, profile=profile)
    assert gate.rejection_reason("runtime.restart") is None


@pytest.mark.parametrize("profile", PROFILES)
def test_the_flight_controller_reboots_while_perched(profile):
    client = _app(profile, **PERCHED)
    state = client.get("/cli/px4/reboot").json()
    assert state["allowed"] is True and state["blocking"] == []
    reply = client.post("/cli/px4/reboot", json={}).json()
    assert reply["accepted"] is True, reply
    assert ("px4_reboot", False, False) in client.daemon.calls
    forced = _app(profile, **PERCHED).post("/cli/px4/reboot", json={"force": True}).json()
    assert forced["accepted"] is True


def test_the_px4_reboot_has_no_cable_hold_argument():
    daemon = Daemon()
    reboot = Px4Reboot(daemon=daemon, vehicle_reason=lambda: None, sleep=lambda _s: None)
    assert reboot.request()["accepted"] is True
    with pytest.raises(TypeError):
        Px4Reboot(daemon=daemon, vehicle_reason=lambda: None, cable_hold=lambda: "x")  # type: ignore[call-arg]


@pytest.mark.parametrize("profile", PROFILES)
def test_the_px4_parameter_baseline_apply_runs_while_perched(profile):
    baseline = Baseline()
    client = _app(profile, **PERCHED, baseline=baseline)
    reply = client.post("/cli/px4/parameter-baseline/apply").json()
    assert reply["accepted"] is True, reply
    assert baseline.applied == 1


@pytest.mark.parametrize("profile", PROFILES)
def test_a_daemon_restart_runs_while_perched(profile):
    client = _app(profile, **PERCHED)
    restart = client.post("/runtime/daemon/restart", headers=_headers(client))
    assert restart.status_code == 200, restart.text
    assert ("restart", "iii-system-daemon.service") in client.systemd.calls


@pytest.mark.parametrize("profile", PROFILES)
def test_constant_parameter_writes_have_no_cable_hold(profile):
    vehicle = _vehicle()
    idle = SimpleNamespace(latest={}, mission_state="idle", active_operation_id=None)
    gate = ConfigurationPermissionGate(
        mission_state_provider=lambda: idle, operation_state_provider=lambda: idle,
        vehicle_state_provider=lambda: vehicle, profile=profile,
    )
    assert gate.mutating_permission(constant=True).allowed is True
    with pytest.raises(TypeError):
        ConfigurationPermissionGate(  # type: ignore[call-arg]
            mission_state_provider=lambda: idle, operation_state_provider=lambda: idle,
            vehicle_state_provider=lambda: vehicle, profile=profile, cable_hold_provider=lambda: "x",
        )


def test_the_cli_endpoints_of_the_cable_hold_are_gone_and_the_payload_state_shows_it():
    client = _app("real", **PERCHED)
    assert client.get("/cli/cable-hold").status_code == 404
    assert "/cli/cable-hold" not in client.get("/openapi.json").json()["paths"]
    assert "cable_hold" not in client.get("/cli/vehicle/status").json()["latest"]
    headers = _headers(client)
    # The caches go stale 2 s after their last message: on a loaded host the requests above
    # (the OpenAPI document) took longer (W7 n1216b 1.3, CI 12-13). Fresh messages, then the read.
    client.payload.handle_gripper_status(SimpleNamespace(gripper_status=PERCHED["gripper_status"]))
    client.awareness.handle_message(SimpleNamespace(drone_location=3, on_cable_id=1, ground_altitude_estimate=0.0))
    client.mission.handle_message(_mission_message([_mode(PERCHED["mode"], active=True)]))
    latest = client.get("/payload/status", headers=headers).json()["latest"]
    assert latest["cable_hold_reason"] == ("the gripper reports CLOSED (latched); Core reports the aircraft on the "
                                           "cable; the cable mission mode cable_charging is active")
    clear = _app("real", gripper_status=0)
    assert clear.get("/payload/status", headers=_headers(clear)).json()["latest"]["cable_hold_reason"] is None


@pytest.mark.parametrize("command_id", sorted(PARAMETERS))
def test_the_remote_cli_path_runs_while_perched(command_id):
    # CLI_CONFIGURATION=remote: iii system stop/restart/shutdown/service post /cli/commands.
    client = _app("real", **PERCHED)
    reply = client.post("/cli/commands", json={
        "request_id": f"cli-{uuid.uuid4()}", "command_id": command_id, "client_label": "remote-cli",
        "parameters": PARAMETERS[command_id],
    }).json()
    assert reply["accepted"] is True, reply

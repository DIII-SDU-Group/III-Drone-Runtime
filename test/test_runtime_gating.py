"""Runtime lifecycle commands and the vehicle state (arming audit D1).

The system daemon decides which lifecycle command is refused in flight, for
every entry point alike (``iii system`` on the Pi, this API and the GUI, the
MCP): the whole-stack stop and restart, every shutdown and stopping the DDS
agent or the arming authority while PX4 reports the aircraft armed or in the
air on real and opti_track. This API adds no gate of its own (the GUI used to
refuse every lifecycle command, boot and start included, also on an unknown
state): it passes ``force`` and the daemon's refusal through.
"""

from fastapi.testclient import TestClient
import pytest

from iii_drone_contracts import TelemetryFieldState, VehicleDomainState
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.daemon.client import DaemonCommandRefused
from iii_drone_runtime.api.safety import (
    RuntimeMutationGate,
    VehicleSafetyState,
    vehicle_safety_state,
)
from iii_drone_runtime.api.system_adapter import RuntimeSystemAdapter
from test_px4_state import _FakeCommandAdapter, _command_status, _ros_cache
from test_runtime_commands import _FakeDaemonClient, _FakeSystemd

ARMED_REPLY = {
    "ok": False,
    "code": "LIFECYCLE_REFUSED_IN_FLIGHT",
    "error": "stop refused: PX4 reports the aircraft armed (a whole-stack stop takes III's PX4 modes away)",
    "refusals": [{"code": "VEHICLE_ARMED", "reason": "PX4 reports the aircraft armed", "resolve": "land",
                  "overridable": False}],
    "blocking": ["VEHICLE_ARMED"],
    "overridable": False,
}
UNKNOWN_REPLY = {
    "ok": False,
    "code": "LIFECYCLE_REFUSED_IN_FLIGHT",
    "error": "stop refused: the Pi's PX4 link has no heartbeat from PX4",
    "refusals": [{"code": "VEHICLE_STATE_UNKNOWN", "reason": "no heartbeat", "resolve": "--force",
                  "overridable": True}],
    "blocking": ["VEHICLE_STATE_UNKNOWN"],
    "overridable": True,
}
GATED = {"stop", "restart", "shutdown", "service_stop", "service_restart"}


class _Daemon(_FakeDaemonClient):
    """The daemon's in-flight rule, faked: ``reply`` refuses the gated commands unless forced past it."""

    def __init__(self, reply=None):
        super().__init__()
        self.reply = reply

    def _gate(self, name, kwargs):
        force = kwargs.get("force", False)
        if self.reply is not None and name in GATED and not (force and self.reply["overridable"]):
            raise DaemonCommandRefused(self.reply["error"], code=self.reply["code"], response=self.reply)

    def stop(self, **kwargs):
        self._gate("stop", kwargs)
        return super().stop(**kwargs)

    def restart(self, **kwargs):
        self._gate("restart", kwargs)
        return super().restart(**kwargs)

    def shutdown(self, **kwargs):
        self._gate("shutdown", kwargs)
        return super().shutdown(**kwargs)

    def service_stop(self, service_id, **kwargs):
        self._gate("service_stop", kwargs)
        return super().service_stop(service_id)

    def service_restart(self, service_id, **kwargs):
        self._gate("service_restart", kwargs)
        return super().service_restart(service_id)

    def lifecycle_check(self, operation, force=False, **fields):
        self.calls.append(("lifecycle_check", operation, force))
        self._gate("stop", {"force": force})
        return {"allowed": True, "refusals": [], "forced": []}


class _Baseline:
    """PX4's parameters match the profile's baseline (its own gate is not under test here)."""

    def rejection_reason(self):
        return None

    def applying(self):
        return False

    def state(self):
        return {"matches": True}


def _client(daemon, *, profile="real", vehicle=None, systemd=None):
    return TestClient(
        create_app(
            settings=RuntimeApiSettings(runtime_id="test-runtime", profile=profile),
            system_adapter=RuntimeSystemAdapter(daemon_client=daemon, systemd=systemd or _FakeSystemd()),
            px4_state_provider=vehicle,
            px4_parameter_baseline=_Baseline(),
        )
    )


def _command(client, command_id, parameters=None, request_id=None):
    return client.post(
        "/commands/actions/start",
        json={"request_id": request_id or f"gate-{command_id}", "command_id": command_id,
              "parameters": parameters or {}},
    ).json()


def _headers(client):
    token = client.post("/session/login", json={}).json()["session_token"]
    return {"Authorization": f"Bearer {token}"}


LIFECYCLE = {
    "runtime.stop": {"cleanup": True},
    "runtime.restart": {"cold": False},
    "runtime.shutdown": {},
    "runtime.service.stop": {"service_id": "micro_ros_agent"},
    "runtime.service.restart": {"service_id": "arming_authority"},
}
RECOVERY = {
    "runtime.boot": {"profile": "real"},
    "runtime.start": {"activate": True},
    "runtime.service.start": {"service_id": "micro_ros_agent"},
    "runtime.stop": {"cleanup": True, "select_nodes": ["charger_gripper"]},
    "runtime.restart": {"cold": True, "select_nodes": ["charger_gripper"]},
}


@pytest.mark.parametrize("command_id", sorted(LIFECYCLE))
def test_the_daemons_in_flight_refusal_reaches_the_gui_with_its_reasons(command_id):
    daemon = _Daemon(ARMED_REPLY)
    response = _command(_client(daemon), command_id, LIFECYCLE[command_id])
    assert response["accepted"] is False
    assert response["message"] == ARMED_REPLY["error"]
    assert response["rejection"]["details"]["daemon_code"] == "LIFECYCLE_REFUSED_IN_FLIGHT"
    assert response["result"]["refusals"][0]["code"] == "VEHICLE_ARMED"
    assert response["result"]["overridable"] is False
    # Force never overrides an armed aircraft.
    forced = _command(_client(daemon), command_id, {**LIFECYCLE[command_id], "force": True}, "forced")
    assert forced["accepted"] is False


@pytest.mark.parametrize("command_id", sorted(LIFECYCLE))
def test_an_unknown_state_is_overridden_by_force(command_id):
    daemon = _Daemon(UNKNOWN_REPLY)
    refused = _command(_client(daemon), command_id, LIFECYCLE[command_id])
    assert refused["accepted"] is False and refused["result"]["overridable"] is True
    forced = _command(_client(daemon), command_id, {**LIFECYCLE[command_id], "force": True}, "forced")
    assert forced["accepted"] is True, forced


@pytest.mark.parametrize("profile", ["real", "opti_track", "hil", "sim"])
@pytest.mark.parametrize("command_id", sorted(RECOVERY))
def test_the_api_itself_refuses_no_lifecycle_command_on_any_vehicle_state(profile, command_id):
    """Boot, start and selected-node commands reach the daemon armed, in the air or unknown."""
    daemon = _Daemon()
    unknown = _LiveVehicle(VehicleDomainState())
    for vehicle in (unknown, _LiveVehicle(_fused(armed=True, in_air=True))):
        response = _command(_client(daemon, profile=profile, vehicle=vehicle), command_id, RECOVERY[command_id])
        assert response["accepted"] is True, response


def test_read_only_status_is_never_refused():
    status = _command(_client(_Daemon(ARMED_REPLY)), "runtime.status")
    assert status["accepted"] is True


# -- the daemon's own restart (POST /runtime/daemon/restart) --------------------------


class _Systemd(_FakeSystemd):
    def __init__(self):
        self.restarted = []

    def restart(self, service):
        self.restarted.append(service)


def test_the_daemon_restart_route_asks_the_daemon_first():
    systemd = _Systemd()
    client = _client(_Daemon(ARMED_REPLY), systemd=systemd)
    refused = client.post("/runtime/daemon/restart", headers=_headers(client))
    assert refused.status_code == 409
    assert refused.json()["detail"]["daemon_code"] == "LIFECYCLE_REFUSED_IN_FLIGHT"
    assert systemd.restarted == []

    systemd = _Systemd()
    unknown = _Daemon(UNKNOWN_REPLY)
    client = _client(unknown, systemd=systemd)
    assert client.post("/runtime/daemon/restart", headers=_headers(client)).status_code == 409
    forced = client.post("/runtime/daemon/restart?force=true", headers=_headers(client))
    assert forced.status_code == 200 and systemd.restarted == ["iii-system-daemon.service"]
    assert ("lifecycle_check", "daemon_restart", True) in unknown.calls


def test_a_daemon_that_is_not_running_has_nothing_to_protect():
    class _Down(_Daemon):
        def ping(self):
            return False

    systemd = _Systemd()
    client = _client(_Down(ARMED_REPLY), systemd=systemd)
    assert client.post("/runtime/daemon/restart", headers=_headers(client)).status_code == 200
    assert systemd.restarted == ["iii-system-daemon.service"]


def test_a_daemon_that_does_not_answer_the_check_counts_as_an_unknown_state():
    class _Silent(_Daemon):
        def lifecycle_check(self, operation, force=False, **fields):
            raise RuntimeError("Timed out waiting for system daemon response")

    systemd = _Systemd()
    client = _client(_Silent(), systemd=systemd)
    refused = client.post("/runtime/daemon/restart", headers=_headers(client))
    assert refused.status_code == 409 and refused.json()["detail"]["overridable"] is True
    assert client.post("/runtime/daemon/restart?force=true", headers=_headers(client)).status_code == 200


# -- the mutation gate stays for ground-only operations the API runs itself ------------


class _LiveVehicle:
    def __init__(self, state):
        self.vehicle = state

    def state(self):
        return self.vehicle

    def dangerous_command_rejection_reason(self):
        return None


def _evidence(value, *, freshness="fresh", disagreement=False):
    return TelemetryFieldState(
        value=value,
        source="PX4 ROS/uXRCE",
        freshness=freshness,
        source_availability="degraded" if disagreement else "available",
        disagreement=disagreement,
        detail="MAVSDK and ROS/uXRCE disagree" if disagreement else None,
    )


def _fused(*, armed=False, in_air=False, freshness="fresh", disagreement=False):
    return VehicleDomainState(
        freshness="fresh",
        source_availability="available",
        armed=armed,
        in_air=in_air,
        telemetry_fields={
            "armed": _evidence(armed, freshness=freshness, disagreement=disagreement),
            "in_air": _evidence(in_air, freshness=freshness),
        },
    )


@pytest.mark.parametrize(
    ("state", "message"),
    [
        (VehicleDomainState(), "vehicle state unknown"),
        (_fused(freshness="stale"), "vehicle state stale"),
        (_fused(disagreement=True), "vehicle armed/in-air sources disagree: MAVSDK and ROS/uXRCE disagree"),
        (_fused(armed=True), "vehicle is armed"),
        (_fused(in_air=True), "vehicle is in flight"),
    ],
)
def test_the_mutation_gate_refuses_unknown_stale_disputed_armed_or_flying(state, message):
    gate = RuntimeMutationGate(profile="opti_track", state_provider=lambda: vehicle_safety_state(state))
    assert gate.rejection_reason("opti_track.calibration.start") == message
    assert RuntimeMutationGate(profile="hil", state_provider=lambda: vehicle_safety_state(state)).rejection_reason(
        "opti_track.calibration.start") is None


def test_disarmed_landed_aircraft_stays_mutable_without_the_mavsdk_transport():
    ros = _ros_cache(armed=False, in_air=False)
    vehicle = _fused_without_mavsdk(ros)

    safety = vehicle_safety_state(vehicle)

    assert vehicle.freshness == "stale"
    assert safety == VehicleSafetyState(known=True, fresh=True, armed=False, in_air=False)
    assert RuntimeMutationGate(profile="real", state_provider=lambda: safety).rejection_reason("runtime.stop") is None


def _fused_without_mavsdk(ros):
    from iii_drone_runtime.api.px4_state import FusedPx4StateProvider

    return FusedPx4StateProvider(
        command_adapter=_FakeCommandAdapter(
            _command_status(
                connected=False,
                source_availability="unavailable",
                degraded_reason="MAVLink endpoint silent",
                armed=None,
                in_air=None,
                nav_state=None,
                last_update_at=None,
            )
        ),
        ros_state=ros,
    ).state()

from datetime import timedelta
from types import SimpleNamespace

from fastapi.testclient import TestClient

from iii_drone_contracts import CommandId, ConfigurationApplyResponse, ParameterApplyResult
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.external_vision import ExternalVisionMonitor
from iii_drone_runtime.api.opti_track_calibration import (
    CALIBRATION_CANCEL_SERVICE,
    CALIBRATION_HOLD_REASON,
    CALIBRATION_HOLD_TIMEOUT_S,
    CALIBRATION_START_SERVICE,
    ConfigurationAlignmentPersister,
    OptiTrackCalibrationMonitor,
)
from iii_drone_runtime.api.safety import RuntimeMutationGate, VehicleSafetyState

from arming_fakes import arming_holds as fake_arming_holds


def _status(state, session_id="calibration-1-100", **values):
    entries = {
        "state": state,
        "session_id": session_id,
        "progress": "0.400",
        "elapsed_s": "12.0",
        "timeout_s": "180.0",
        "hint": "rotate about more axes: roll it left and right",
        "rotation_deg": "310.0",
        "axis_spread": "0.080",
        "residual_deg": "1.200",
        "uncertainty_deg": "0.900",
        "lag_ms": "35.0",
        "windows": "88",
        "result_roll_deg": "0.000",
        "result_pitch_deg": "0.000",
        "result_yaw_deg": "0.000",
        "applied_yaw_deg": "0.000",
        **values,
    }
    return SimpleNamespace(
        message=values.get("message", entries["hint"]),
        values=[SimpleNamespace(key=key, value=value) for key, value in entries.items()],
    )


class _Persister:
    def __init__(self, outcome=(True, "saved")):
        self.calls = []
        self.outcome = outcome

    def persist(self, roll_deg, pitch_deg, yaw_deg):
        self.calls.append((roll_deg, pitch_deg, yaw_deg))
        return self.outcome


def _monitor(persister=None):
    return OptiTrackCalibrationMonitor(
        enabled=True,
        persister=persister,
        run_in_background=lambda work: work(),
    )


def test_status_is_parsed_into_the_calibration_state():
    monitor = _monitor()
    monitor.handle_status_message(_status("collecting"))

    state = monitor.state()

    assert state.state == "collecting"
    assert state.session_id == "calibration-1-100"
    assert state.progress == 0.4
    assert state.hint == "rotate about more axes: roll it left and right"
    assert state.rotation_deg == 310.0
    assert state.axis_spread == 0.08
    assert state.uncertainty_deg == 0.9
    assert state.lag_ms == 35.0
    assert state.windows == 88
    assert state.freshness == "fresh"
    assert state.persisted is None


def test_a_collecting_status_goes_stale_but_a_finished_one_does_not():
    monitor = _monitor()
    monitor.handle_status_message(_status("collecting"))
    later = monitor.state().timestamp + timedelta(seconds=10)
    assert monitor.state(later).freshness == "stale"

    monitor.handle_status_message(_status("cancelled"))
    later = monitor.state().timestamp + timedelta(seconds=600)
    assert monitor.state(later).freshness == "fresh"


def test_a_successful_session_is_persisted_once():
    persister = _Persister()
    monitor = _monitor(persister)
    succeeded = _status("succeeded", result_roll_deg="1.250", result_pitch_deg="-0.500", result_yaw_deg="89.750")

    monitor.handle_status_message(succeeded)
    monitor.handle_status_message(succeeded)  # the latched status again

    assert persister.calls == [(1.25, -0.5, 89.75)]
    state = monitor.state()
    assert state.persisted is True
    assert state.persist_message == "saved"
    assert state.result_yaw_deg == 89.75

    # A new session is persisted again.
    monitor.handle_status_message(_status("succeeded", session_id="calibration-2-200", result_yaw_deg="90.000"))
    assert persister.calls[-1] == (0.0, 0.0, 90.0)


def test_a_failed_save_is_reported_and_failed_sessions_are_not_saved():
    persister = _Persister((False, "the alignment was not saved: vehicle is armed"))
    monitor = _monitor(persister)
    monitor.handle_status_message(_status("failed"))
    assert persister.calls == []

    monitor.handle_status_message(_status("succeeded", session_id="calibration-3-300"))
    state = monitor.state()
    assert state.persisted is False
    assert "vehicle is armed" in state.persist_message


def test_the_calibration_rides_the_external_vision_state():
    monitor = _monitor()
    monitor.handle_status_message(_status("collecting"))
    vision = ExternalVisionMonitor(enabled=True, calibration=monitor)

    state = vision.state(origin_valid=None, origin_timestamp=None)

    assert state.calibration is not None
    assert state.calibration.state == "collecting"


def test_disabled_outside_opti_track():
    monitor = OptiTrackCalibrationMonitor(enabled=False)
    assert monitor.subscribe(object()) == []
    assert monitor.state() is None


class _Controller:
    def __init__(self, ok=True):
        self.requests = []
        self.ok = ok

    def manifest(self):
        parameter = lambda name: SimpleNamespace(node_id="/opti_track/pose_relay", name=f"/opti_track/pose_relay/{name}")
        group = SimpleNamespace(parameters=[
            parameter("rigid_body_id"),
            parameter("body_alignment_roll_deg"),
            parameter("body_alignment_pitch_deg"),
            parameter("body_alignment_yaw_deg"),
        ])
        return SimpleNamespace(nodes=[SimpleNamespace(groups=[group])])

    def apply(self, request):
        self.requests.append(request)
        return ConfigurationApplyResponse(
            ok=self.ok,
            results=[
                ParameterApplyResult(node_id=edit.node_id, name=edit.name, success=self.ok,
                                     message=None if self.ok else "vehicle is armed")
                for edit in request.edits
            ],
        )


def test_the_persister_writes_all_three_parameters_in_one_transaction():
    controller = _Controller()
    persister = ConfigurationAlignmentPersister(controller_provider=lambda: controller)

    ok, message = persister.persist(1.23456, -0.5, 89.75)

    assert ok is True
    assert "next start" in message
    (request,) = controller.requests
    assert [(edit.name.rsplit("/", 1)[-1], edit.value) for edit in request.edits] == [
        ("body_alignment_roll_deg", 1.235),
        ("body_alignment_pitch_deg", -0.5),
        ("body_alignment_yaw_deg", 89.75),
    ]
    assert all(isinstance(edit.value, float) for edit in request.edits)
    assert request.operator_id == "opti-track-calibration"


def test_the_persister_reports_a_refused_apply_and_missing_parameters():
    ok, message = ConfigurationAlignmentPersister(controller_provider=lambda: _Controller(ok=False)).persist(0, 0, 90)
    assert ok is False and "vehicle is armed" in message

    empty = SimpleNamespace(manifest=lambda: SimpleNamespace(nodes=[]))
    ok, message = ConfigurationAlignmentPersister(controller_provider=lambda: empty).persist(0, 0, 90)
    assert ok is False and "deploy the configuration" in message


class _Relay:
    def __init__(self, responses=None):
        self.calls = []
        self.responses = responses or {}

    def call(self, service):
        self.calls.append(service)
        return self.responses.get(service, (True, "calibration-1-100"))


def _client(profile, relay, *, armed=False, holds=None):
    gate = RuntimeMutationGate(
        VehicleSafetyState(known=True, fresh=True, armed=armed, in_air=False), profile=profile
    )
    client = TestClient(create_app(
        settings=RuntimeApiSettings(runtime_id="iii-runtime", runtime_name="III Runtime", profile=profile),
        opti_track_calibration_service=relay,
        mutation_gate=gate,
        arming_holds=holds if holds is not None else fake_arming_holds(),
    ))
    return client


def _start(client, command_id, path="/commands/actions/start"):
    return client.post(path, json={"request_id": f"req-{command_id}", "command_id": command_id}).json()


def test_start_and_cancel_call_the_relay_in_the_opti_track_profile():
    relay = _Relay()
    client = _client("opti_track", relay)

    started = _start(client, CommandId.OPTI_TRACK_CALIBRATION_START.value)
    cancelled = _start(client, CommandId.OPTI_TRACK_CALIBRATION_CANCEL.value)

    assert started["accepted"] is True, started
    assert started["result"]["relay"] == "calibration-1-100"
    assert cancelled["accepted"] is True
    assert relay.calls == [CALIBRATION_START_SERVICE, CALIBRATION_CANCEL_SERVICE]


def test_the_cli_reaches_the_same_commands():
    relay = _Relay()
    response = _start(_client("opti_track", relay), CommandId.OPTI_TRACK_CALIBRATION_START.value, "/cli/commands")
    assert response["accepted"] is True
    assert relay.calls == [CALIBRATION_START_SERVICE]


def test_other_profiles_reject_the_calibration():
    for profile in ("real", "sim", "hil"):
        relay = _Relay()
        response = _start(_client(profile, relay), CommandId.OPTI_TRACK_CALIBRATION_START.value)
        assert response["accepted"] is False, profile
        assert response["rejection"]["code"] == "profile_restricted"
        assert relay.calls == []


def test_an_armed_vehicle_cannot_start_a_calibration_but_can_cancel_one():
    relay = _Relay()
    client = _client("opti_track", relay, armed=True)

    started = _start(client, CommandId.OPTI_TRACK_CALIBRATION_START.value)
    cancelled = _start(client, CommandId.OPTI_TRACK_CALIBRATION_CANCEL.value)

    assert started["accepted"] is False
    assert started["rejection"]["code"] == "forbidden"
    assert "armed" in started["message"]
    assert cancelled["accepted"] is True
    assert relay.calls == [CALIBRATION_CANCEL_SERVICE]


def test_a_relay_refusal_is_a_rejection_with_its_reason():
    relay = _Relay({CALIBRATION_START_SERVICE: (False, "no OptiTrack pose of rigid body 10")})
    response = _start(_client("opti_track", relay), CommandId.OPTI_TRACK_CALIBRATION_START.value)
    assert response["accepted"] is False
    assert response["rejection"]["code"] == "conflict"
    assert "no OptiTrack pose" in response["message"]


# -- the arming hold (arming audit C5) ----------------------------------------------------

HOLD = "runtime_api/opti_track_calibration/1"


def test_arming_is_held_from_the_start_until_the_session_is_cancelled():
    relay = _Relay()
    holds = fake_arming_holds()
    client = _client("opti_track", relay, holds=holds)
    assert _start(client, CommandId.OPTI_TRACK_CALIBRATION_START.value)["accepted"] is True
    assert holds.wanted()[HOLD] == CALIBRATION_HOLD_REASON
    assert _start(client, CommandId.OPTI_TRACK_CALIBRATION_CANCEL.value)["accepted"] is True
    assert HOLD not in holds.wanted()


def test_the_hold_ends_when_the_result_is_persisted_or_the_session_fails():
    holds = fake_arming_holds()
    persisted = []

    class Persister:
        def persist(self, roll, pitch, yaw):
            # Still held while the result is written.
            persisted.append(dict(holds.wanted()))
            return True, "saved"

    monitor = OptiTrackCalibrationMonitor(enabled=True, persister=Persister(), run_in_background=lambda work: work())
    owner = holds.acquire("opti_track_calibration", CALIBRATION_HOLD_REASON, 300.0)
    monitor.hold_until_done(owner, holds.release_owner)
    monitor.handle_status_message(_status("collecting", "s-1"))
    assert owner in holds.wanted()
    monitor.handle_status_message(_status("succeeded", "s-1"))
    assert persisted and owner in persisted[0]
    assert owner not in holds.wanted()

    failed = holds.acquire("opti_track_calibration", CALIBRATION_HOLD_REASON, 300.0)
    monitor.hold_until_done(failed, holds.release_owner)
    monitor.handle_status_message(_status("failed", "s-2"))
    assert failed not in holds.wanted()


def test_a_start_is_refused_before_the_relay_without_a_reachable_authority():
    relay = _Relay()
    holds = fake_arming_holds(reachable=False)
    response = _start(_client("opti_track", relay, holds=holds), CommandId.OPTI_TRACK_CALIBRATION_START.value)
    assert response["accepted"] is False
    assert response["message"].startswith("arming cannot be held during the calibration")
    assert relay.calls == [] and holds.wanted() == {}


def test_a_hung_calibration_hold_ends_at_its_timeout():
    holds = fake_arming_holds()
    client = _client("opti_track", _Relay(), holds=holds)
    _start(client, CommandId.OPTI_TRACK_CALIBRATION_START.value)
    holds.fake_clock.now += CALIBRATION_HOLD_TIMEOUT_S
    holds.send_due()
    assert HOLD not in holds.wanted()

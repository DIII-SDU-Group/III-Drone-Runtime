from datetime import timedelta
from types import SimpleNamespace

from fastapi.testclient import TestClient

from iii_drone_contracts import CommandId
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.external_vision import ExternalVisionMonitor
from iii_drone_runtime.api.opti_track_calibration import (
    CALIBRATION_CANCEL_SERVICE,
    CALIBRATION_HOLD_REASON,
    CALIBRATION_HOLD_TIMEOUT_S,
    CALIBRATION_RELOAD_SERVICE,
    CALIBRATION_START_SERVICE,
    FileAlignmentPersister,
    OptiTrackCalibrationMonitor,
)
from iii_drone_runtime.opti_track_calibration_file import load_calibration, read_calibration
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

    def persist(self, status):
        self.calls.append((status["result_roll_deg"], status["result_pitch_deg"], status["result_yaw_deg"]))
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


def test_a_session_the_relay_already_loaded_from_the_file_is_never_saved_again():
    # The Runtime API restarted after saving it: the relay's latched status
    # still says succeeded, but also that the file holds this session.
    persister = _Persister()
    monitor = _monitor(persister)
    monitor.handle_status_message(_status(
        "succeeded", result_saved="true", calibration_file="/cal/calibration.yaml", calibrated="true",
    ))
    assert persister.calls == []
    state = monitor.state()
    assert state.persisted is True
    assert state.persist_message == "saved to /cal/calibration.yaml"


def test_the_relay_calibration_values_are_parsed():
    monitor = _monitor()
    monitor.handle_status_message(_status(
        "idle", rigid_body_id="10", calibration_file="/cal/calibration.yaml", calibrated="false",
        calibration_message="no calibration file at /cal/calibration.yaml", applied_yaw_deg="nan",
    ))
    state = monitor.state()
    assert state.rigid_body_id == 10
    assert state.calibration_file == "/cal/calibration.yaml"
    assert state.calibrated is False
    assert state.calibration_message == "no calibration file at /cal/calibration.yaml"
    assert state.applied_yaw_deg is None
    assert monitor.relay_status()["rigid_body_id"] == 10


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


def _succeeded(path, **values):
    return {
        "state": "succeeded",
        "session_id": "calibration-4-400",
        "rigid_body_id": 10,
        "calibration_file": str(path),
        "result_roll_deg": 1.23456,
        "result_pitch_deg": -0.5,
        "result_yaw_deg": 89.75,
        "residual_deg": 1.4,
        "uncertainty_deg": 0.26,
        "lag_ms": 10.0,
        **values,
    }


class _ReloadingRelay:
    def __init__(self, path, answer=None):
        self.path = path
        self.calls = []
        self.answer = answer

    def call(self, service):
        self.calls.append(service)
        if self.answer is not None:
            return self.answer
        load = load_calibration(self.path, 10)
        return load.calibrated, "forwarding with yaw 89.75 deg" if load.calibrated else f"not calibrated: {load.reason}"


def test_the_persister_writes_the_calibration_file_and_has_the_relay_reload_it(tmp_path):
    path = tmp_path / "opti_track" / "calibration.yaml"
    relay = _ReloadingRelay(path)
    persister = FileAlignmentPersister(service=relay, environment={"CONFIG_BASE_DIR": str(tmp_path)})

    ok, message = persister.persist(_succeeded(path))

    assert ok is True, message
    assert message == f"saved to {path}; the relay is forwarding with yaw 89.75 deg"
    assert relay.calls == [CALIBRATION_RELOAD_SERVICE]
    stored = read_calibration(path)
    assert (stored.rigid_body_id, stored.roll_deg, stored.pitch_deg, stored.yaw_deg) == (10, 1.23456, -0.5, 89.75)
    assert stored.source == "calibration"
    assert stored.session_id == "calibration-4-400"
    assert (stored.residual_deg, stored.uncertainty_deg, stored.delay_ms) == (1.4, 0.26, 10.0)
    assert stored.calibrated_at is not None

    # A second calibration keeps the first as the backup.
    ok, _ = persister.persist(_succeeded(path, session_id="calibration-5-500", result_yaw_deg=90.5))
    assert ok is True
    assert read_calibration(path).yaw_deg == 90.5
    assert read_calibration(path.with_name("calibration.yaml.bak")).yaw_deg == 89.75


def test_the_persister_reports_a_relay_that_does_not_take_the_file(tmp_path):
    path = tmp_path / "opti_track" / "calibration.yaml"
    persister = FileAlignmentPersister(
        service=_ReloadingRelay(path, answer=(False, "the vehicle is armed; the relay keeps its calibration")),
        environment={"CONFIG_BASE_DIR": str(tmp_path)},
    )
    ok, message = persister.persist(_succeeded(path))
    assert ok is True  # saved; the relay reads it on its next start or reload
    assert "the relay did not take it: the vehicle is armed" in message


def test_the_persister_writes_only_the_file_and_rigid_body_the_relay_reads(tmp_path):
    path = tmp_path / "opti_track" / "calibration.yaml"
    relay = _ReloadingRelay(path)
    persister = FileAlignmentPersister(service=relay, environment={"CONFIG_BASE_DIR": str(tmp_path / "other")})
    ok, message = persister.persist(_succeeded(path))
    assert ok is False
    assert f"the pose relay reads {path}, but the runtime would write" in message

    persister = FileAlignmentPersister(
        service=relay,
        environment={"CONFIG_BASE_DIR": str(tmp_path), "III_OPTI_TRACK_RIGID_BODY_ID": "11"},
    )
    ok, message = persister.persist(_succeeded(path))
    assert ok is False
    assert "runs rigid body 10, but this host is provisioned for rigid body 11" in message

    persister = FileAlignmentPersister(service=relay, environment={"CONFIG_BASE_DIR": str(tmp_path)})
    ok, message = persister.persist(_succeeded(path, calibration_file=None))
    assert ok is False and "has not reported its calibration file" in message
    assert not path.exists()
    assert relay.calls == []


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
        def persist(self, status):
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


# --- The one-time import of the retired managed-parameter calibration ---------------

from iii_drone_runtime.api.opti_track_calibration import (  # noqa: E402
    find_legacy_calibration,
    import_legacy_calibration,
)

LEGACY = {
    "/opti_track/pose_relay/rigid_body_id": 10,
    "/opti_track/pose_relay/body_alignment_roll_deg": 1.1,
    "/opti_track/pose_relay/body_alignment_pitch_deg": -0.2,
    "/opti_track/pose_relay/body_alignment_yaw_deg": 88.47,
}


def _living_set(base, values):
    path = base / "iii_drone" / "parameter_sets" / "opti_track" / "tracked" / "default.yaml"
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = ["/**:", "  ros__parameters:", "    /mission/manual_stick_input_threshold: 0.1"]
    lines += [f"    {name}: {value}" for name, value in values.items()]
    path.write_text("\n".join(lines) + "\n")
    return path


def _shadow(base, values, *, manifest="a" * 64, active=True):
    import json

    path = base / "iii_drone" / "shadows" / "opti_track" / manifest / "tracked" / "default.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({
        "set_reference": "tracked/default.yaml",
        "entries": {
            name: {"value": value, "restorable": active, "active_at_retirement": active}
            for name, value in values.items()
        },
    }))
    return path


def _relay_status(base, rigid_body_id=10):
    return {"rigid_body_id": rigid_body_id, "calibration_file": str(base / "opti_track" / "calibration.yaml")}


def _import(base, relay=None, **status):
    return import_legacy_calibration(
        relay_status={**_relay_status(base), **status},
        service=relay,
        environment={"CONFIG_BASE_DIR": str(base)},
    )


def test_a_non_zero_legacy_calibration_is_imported_once_from_the_living_set(tmp_path):
    source = _living_set(tmp_path, LEGACY)
    path = tmp_path / "opti_track" / "calibration.yaml"
    relay = _ReloadingRelay(path)

    imported, message, details = _import(tmp_path, relay)

    assert imported is True, message
    assert f"from {source} into {path}" in message
    assert "the relay is forwarding" in message
    assert relay.calls == [CALIBRATION_RELOAD_SERVICE]
    stored = read_calibration(path)
    assert (stored.rigid_body_id, stored.roll_deg, stored.pitch_deg, stored.yaw_deg) == (10, 1.1, -0.2, 88.47)
    assert stored.source == "legacy-import"
    assert stored.imported_from == str(source)
    assert stored.imported_at is not None and stored.calibrated_at is None
    assert details["legacy_rigid_body_id"] == 10

    # Never repeated: a calibration file exists now, and an import never replaces one.
    before = path.read_bytes()
    again, message, _ = _import(tmp_path, relay)
    assert again is False
    assert f"a calibration file already exists at {path}" in message
    assert path.read_bytes() == before
    assert relay.calls == [CALIBRATION_RELOAD_SERVICE]


def test_the_retired_values_are_found_in_the_reconciliation_shadow(tmp_path):
    # Reconciliation removed the keys from the set and kept them in a shadow.
    _living_set(tmp_path, {})
    _shadow(tmp_path, {**LEGACY, "/opti_track/pose_relay/body_alignment_yaw_deg": 0.0}, manifest="b" * 64,
            active=False)
    newest = _shadow(tmp_path, LEGACY)

    legacy = find_legacy_calibration({"CONFIG_BASE_DIR": str(tmp_path)})
    assert legacy is not None
    assert (legacy.yaw_deg, legacy.rigid_body_id, legacy.source) == (88.47, 10, str(newest))

    imported, message, _ = _import(tmp_path)
    assert imported is True, message
    assert "the relay reads it on its next start" in message  # no relay service given


def test_a_zero_legacy_alignment_means_calibration_needed(tmp_path):
    _living_set(tmp_path, {**LEGACY, "/opti_track/pose_relay/body_alignment_roll_deg": 0.0,
                           "/opti_track/pose_relay/body_alignment_pitch_deg": 0.0,
                           "/opti_track/pose_relay/body_alignment_yaw_deg": 0.0})
    imported, message, _ = _import(tmp_path)
    assert imported is False
    assert "is zero, so the aircraft was never calibrated; calibration needed" in message
    assert not (tmp_path / "opti_track" / "calibration.yaml").exists()


def test_nothing_to_import_or_another_rigid_body_is_refused(tmp_path):
    imported, message, _ = _import(tmp_path)
    assert imported is False and "holds no body alignment" in message

    _living_set(tmp_path, {**LEGACY, "/opti_track/pose_relay/rigid_body_id": 7})
    imported, message, _ = _import(tmp_path)
    assert imported is False
    assert "belongs to rigid body 7, the relay runs rigid body 10" in message

    imported, message, _ = import_legacy_calibration(
        relay_status=None, service=None, environment={"CONFIG_BASE_DIR": str(tmp_path)}
    )
    assert imported is False and "has not reported its calibration file" in message
    assert not (tmp_path / "opti_track" / "calibration.yaml").exists()


def test_the_import_command_is_opti_track_only_and_needs_the_relay(tmp_path):
    relay = _Relay()
    response = _start(_client("real", relay), CommandId.OPTI_TRACK_CALIBRATION_IMPORT.value)
    assert response["rejection"]["code"] == "profile_restricted"

    armed = _start(_client("opti_track", relay, armed=True), CommandId.OPTI_TRACK_CALIBRATION_IMPORT.value)
    assert armed["rejection"]["code"] == "forbidden"

    response = _start(_client("opti_track", relay), CommandId.OPTI_TRACK_CALIBRATION_IMPORT.value, "/cli/commands")
    assert response["accepted"] is False
    assert response["rejection"]["code"] == "conflict"
    assert "has not reported its calibration file" in response["message"]
    assert relay.calls == []

"""POST /cli/configuration/sync-defaults: iii config sync through the configuration server."""

from types import SimpleNamespace
import json

import pytest

from fastapi.testclient import TestClient

from iii_drone_runtime.api import configuration as configuration_module
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.arming_holds import RuntimeArmingHolds
from iii_drone_runtime.api.configuration import RosConfigurationServerAdapter
from iii_drone_runtime.api.configuration_sync import vehicle_refusal
from iii_drone_runtime.api.safety import VehicleSafetyState

from test_configuration_api import (
    _FakeConfigurationServer,
    _StoppedConfigurationServer,
    _client,
    _headers,
    _mission_cache,
    _operation_cache,
    _vehicle_provider,
)

EDITS = [
    {"name": "/control/gains/p", "value": 2.5},
    {"name": "/control/immutable_name", "value": "beta"},
]


def _transaction(revision: int) -> dict:
    return {
        "schema": "iii.configuration-transaction-result/v1",
        "ok": True,
        "status": "committed",
        "session_id": "a" * 64,
        "transaction_id": f"{revision:x}" * 64,
        "request_id": "config-sync-x",
        "revision": revision,
        "reason": None,
        "observed_values": {"/control/gains/p": 2.5},
        "results": [],
        "persistence_reference": "tracked/default.yaml",
        "idempotent_replay": False,
    }


class _SyncingServer(_FakeConfigurationServer):
    def __init__(self):
        super().__init__()
        self.synced = []

    def sync_default_parameter_set(self, document):
        self.synced.append(document)
        self.revision += 1
        self.values["/control/gains/p"] = 2.5
        self.pending["/control/immutable_name"] = "beta"
        self.current_snapshot_id = self.default_snapshot_id = "tracked/default.yaml"
        return {
            "schema": "iii.configuration-default-sync-result/v1",
            "ok": True,
            "status": "committed",
            "reason": None,
            "runtime_profile": "sim",
            "set": "tracked/default.yaml",
            "snapshot": "snapshots/pre_sync_20261209T101500Z.yaml",
            "selected": True,
            "live": ["/control/gains/p"],
            "pending": ["/control/immutable_name"],
            "not_running": [],
            "restored": None,
            "revision": self.revision,
            "transaction": _transaction(self.revision),
        }


def _sync(client, **overrides):
    body = {
        "runtime_profile": "sim",
        "edits": EDITS,
        "expected_revision": 0,
        "expected_default_sha256": "c" * 64,
        "sections": None,
        **overrides,
    }
    return client.post("/cli/configuration/sync-defaults", json=body)


def test_a_disarmed_aircraft_is_synced_and_the_revision_published():
    adapter = _SyncingServer()
    client = _client(adapter, vehicle_provider=_vehicle_provider(armed=False, in_air=False))

    response = _sync(client)

    assert response.status_code == 200, response.text
    body = response.json()
    assert body["accepted"] is True and body["result"]["ok"] is True
    assert body["result"]["pending"] == ["/control/immutable_name"]
    document = adapter.synced[0]
    assert document["schema"] == "iii.configuration-default-sync-request/v1"
    assert document["edits"] == EDITS
    assert document["expected_revision"] == 0
    assert document["expected_default_sha256"] == "c" * 64
    events = client.get("/events/recent", headers=_headers(client)).json()
    assert [e for e in events if e["category"] == "configuration_revision"]
    assert any(e.get("command_id") == "configuration.sync_defaults" for e in events)


@pytest.mark.parametrize("in_air", [False, True])
def test_an_armed_or_flying_aircraft_is_refused_even_with_force(in_air):
    adapter = _SyncingServer()
    client = _client(
        adapter, vehicle_provider=_vehicle_provider(armed=not in_air, in_air=in_air)
    )

    body = _sync(client, force=True).json()

    assert body["accepted"] is False and body["overridable"] is False
    assert body["message"] in {"vehicle is armed", "vehicle is in flight"}
    assert adapter.synced == []


@pytest.mark.parametrize(
    "provider",
    [
        _vehicle_provider(available=False),
        _vehicle_provider(fresh=False),
    ],
)
def test_an_unknown_vehicle_state_needs_force(provider):
    adapter = _SyncingServer()
    client = _client(adapter, vehicle_provider=provider)

    refused = _sync(client).json()
    assert refused["accepted"] is False and refused["overridable"] is True
    assert adapter.synced == []

    forced = _sync(client, force=True).json()
    assert forced["accepted"] is True and forced["result"]["ok"] is True
    assert len(adapter.synced) == 1


@pytest.mark.parametrize("profile", ["sim", "hil"])
def test_virtual_profiles_are_not_gated(profile):
    adapter = _SyncingServer()
    client = _client(
        adapter, profile=profile, vehicle_provider=_vehicle_provider(armed=True, in_air=True)
    )

    body = _sync(client).json()

    assert body["accepted"] is True and len(adapter.synced) == 1


def test_a_mission_in_progress_refuses_the_sync_even_with_force():
    adapter = _SyncingServer()
    client = _client(adapter, mission_active=True)

    body = _sync(client, force=True).json()

    assert body["accepted"] is False and "Mission mode" in body["message"]
    assert adapter.synced == []


def test_another_profile_than_the_servers_is_a_conflict():
    adapter = _SyncingServer()
    client = _client(adapter)

    response = _sync(client, runtime_profile="opti_track")

    assert response.status_code == 409
    assert adapter.synced == []


def test_the_sync_answers_503_while_the_server_is_unreachable():
    response = _sync(_client(_StoppedConfigurationServer()))
    assert response.status_code == 503


def test_a_server_refusal_is_returned_with_the_restore_state():
    adapter = _SyncingServer()

    def refuse(document):
        adapter.synced.append(document)
        return {
            "schema": "iii.configuration-default-sync-result/v1",
            "ok": False,
            "status": "aborted",
            "reason": "/node_b rejected update: rejected by node",
            "runtime_profile": "sim",
            "set": "tracked/default.yaml",
            "snapshot": None,
            "selected": False,
            "live": ["/control/gains/p"],
            "pending": [],
            "not_running": [],
            "restored": True,
            "revision": 0,
            "transaction": None,
        }

    adapter.sync_default_parameter_set = refuse
    client = _client(adapter)

    body = _sync(client).json()

    assert body["accepted"] is True
    assert body["result"]["ok"] is False and body["result"]["restored"] is True


def test_bad_bodies_are_rejected_before_any_write():
    adapter = _SyncingServer()
    client = _client(adapter)

    assert _sync(client, edits=[]).status_code == 400
    assert _sync(client, expected_revision=-1).status_code == 400
    assert _sync(client, edits=[{"name": "/x"}]).status_code == 400
    assert adapter.synced == []


@pytest.mark.parametrize(
    ("state", "reason", "overridable"),
    [
        (VehicleSafetyState(known=True, fresh=True, armed=False, in_air=False), None, None),
        (VehicleSafetyState(known=True, fresh=True, armed=True, in_air=False), "vehicle is armed", False),
        # A stale or disputed armed reading is still never overridden.
        (VehicleSafetyState(known=True, fresh=False, armed=True, in_air=False), "vehicle is armed", False),
        (VehicleSafetyState(known=True, fresh=True, armed=True, in_air=False, degraded=True), "vehicle is armed", False),
        (VehicleSafetyState(known=False, fresh=False), "vehicle state unknown", True),
        (VehicleSafetyState(known=True, fresh=True, armed=False, in_air=False, degraded=True), "vehicle state degraded", True),
    ],
)
def test_vehicle_refusal(state, reason, overridable):
    found = vehicle_refusal(state)
    assert (found.reason if found else None) == reason
    assert (found.overridable if found else None) == overridable


def test_ros_adapter_calls_the_default_sync_service_and_validates_the_result(monkeypatch):
    adapter = RosConfigurationServerAdapter(node=object())
    captured = []
    result = _SyncingServer().sync_default_parameter_set({})

    def call(request):
        captured.append(request.request_json)
        return SimpleNamespace(
            success=True,
            message="",
            result_json=json.dumps(result, sort_keys=True, separators=(",", ":")),
        )

    def call_service(service_type, service_name, *, response_timeout_sec):
        assert (service_type, service_name) == (
            "ApplyConfigurationTransaction",
            "sync_default_parameter_set",
        )
        assert response_timeout_sec == configuration_module.CONFIGURATION_TRANSACTION_TIMEOUT_SECONDS
        return {"request": SimpleNamespace(request_json=""), "call": call}

    monkeypatch.setattr(adapter, "_call_service", call_service)
    document = {"schema": "iii.configuration-default-sync-request/v1", "edits": EDITS}

    assert adapter.sync_default_parameter_set(document) == result
    assert captured == [json.dumps(document, sort_keys=True, separators=(",", ":"))]

    broken = {**result, "extra": 1}
    monkeypatch.setattr(
        adapter,
        "_call_service",
        lambda *_a, **_k: {
            "request": SimpleNamespace(request_json=""),
            "call": lambda _r: SimpleNamespace(
                success=True, message="", result_json=json.dumps(broken, sort_keys=True, separators=(",", ":"))
            ),
        },
    )
    with pytest.raises(RuntimeError, match="fields are invalid"):
        adapter.sync_default_parameter_set(document)


# --- The arming hold ------------------------------------------------------------------

OWNER = "runtime_api/configuration_sync"


def _holds(*, authority: bool) -> RuntimeArmingHolds:
    holds = RuntimeArmingHolds(node_provider=lambda: None)
    if authority:
        holds.handle_status(
            SimpleNamespace(px4_registered=True, px4_detail="", arming_denied=False, holds=[])
        )
    return holds


def _held_client(adapter, holds, *, profile="real"):
    return TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="test-runtime",
                runtime_name="Test Runtime",
                lease_timeout_seconds=60.0,
                profile=profile,
            ),
            mission_status=_mission_cache(),
            operation_status=_operation_cache(),
            configuration_adapter=adapter,
            px4_state_provider=_vehicle_provider(),
            arming_holds=holds,
        )
    )


def test_arming_is_held_from_the_gate_until_the_servers_result():
    adapter = _SyncingServer()
    holds = _holds(authority=True)
    seen = []
    sync = adapter.sync_default_parameter_set

    def observed(document):
        seen.append(holds.wanted())
        return sync(document)

    adapter.sync_default_parameter_set = observed
    client = _held_client(adapter, holds)

    assert _sync(client).json()["result"]["ok"] is True
    assert seen == [{OWNER: "configuration default sync running"}]
    assert OWNER not in holds.wanted()


def test_a_refused_gate_places_no_hold():
    adapter = _SyncingServer()
    holds = _holds(authority=True)
    placed = []
    original = holds.hold
    holds.hold = lambda name, reason: (placed.append(name), original(name, reason))
    client = TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="t", runtime_name="t", lease_timeout_seconds=60.0, profile="real"
            ),
            mission_status=_mission_cache(),
            operation_status=_operation_cache(),
            configuration_adapter=adapter,
            px4_state_provider=_vehicle_provider(armed=True),
            arming_holds=holds,
        )
    )

    body = _sync(client, force=True).json()

    assert body["accepted"] is False
    assert "configuration_sync" not in placed and adapter.synced == []


def test_the_hold_is_released_when_the_server_fails():
    adapter = _SyncingServer()
    holds = _holds(authority=True)

    def fail(document):
        raise RuntimeError("server crashed")

    adapter.sync_default_parameter_set = fail
    client = _held_client(adapter, holds)

    try:
        _sync(client)
    except RuntimeError:
        pass
    assert OWNER not in holds.wanted()


def test_the_file_write_hold_is_placed_and_released_when_an_authority_runs():
    holds = _holds(authority=True)
    client = _held_client(_SyncingServer(), holds)

    held = client.post("/cli/configuration/sync-hold", json={"hold": True}).json()
    assert held == {"authority": True, "held": True}
    assert holds.wanted() == {OWNER: "configuration default sync writing the living files"}

    released = client.post("/cli/configuration/sync-hold", json={"hold": False}).json()
    assert released["held"] is False and OWNER not in holds.wanted()


def test_without_an_authority_the_file_write_holds_nothing():
    holds = _holds(authority=False)
    client = _held_client(_SyncingServer(), holds)

    assert client.post("/cli/configuration/sync-hold", json={"hold": True}).json() == {
        "authority": False,
        "held": False,
    }
    assert holds.wanted() == {}


def test_a_file_write_hold_the_cli_never_releases_ends_with_its_lease():
    import threading

    from fastapi import FastAPI

    from iii_drone_runtime.api.configuration_sync import register_configuration_sync_route
    from iii_drone_runtime.api.events import RuntimeEventLog

    holds = _holds(authority=True)
    released = threading.Event()
    original = holds.release

    def release(name):
        original(name)
        released.set()

    holds.release = release
    app = FastAPI()
    register_configuration_sync_route(
        app,
        controller=SimpleNamespace(),
        profile="real",
        vehicle_state=lambda: None,
        event_log=RuntimeEventLog(),
        arming_holds=holds,
        lease_s=0.05,
    )

    assert TestClient(app).post("/cli/configuration/sync-hold", json={"hold": True}).json()["held"]
    assert released.wait(2.0)
    assert OWNER not in holds.wanted()

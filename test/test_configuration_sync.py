"""POST /cli/configuration/sync-defaults: iii config sync through the configuration server."""

from types import SimpleNamespace
import json

import pytest

from fastapi.testclient import TestClient

from iii_drone_runtime.api import configuration as configuration_module
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.configuration import RosConfigurationServerAdapter
from iii_drone_runtime.api.configuration_sync import vehicle_refusal
from iii_drone_runtime.api.safety import VehicleSafetyState

from arming_fakes import arming_holds as fake_arming_holds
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
#
# The configuration server holds arming around the sync itself, as around
# every write (arming audit D2): the Runtime places no hold of its own. The
# file write's hold is the generic CLI lease (test_arming_lease.py).


def test_the_runtime_places_no_hold_of_its_own_around_the_sync():
    adapter = _SyncingServer()
    holds = fake_arming_holds()
    seen = []
    sync = adapter.sync_default_parameter_set

    def observed(document):
        seen.append(holds.wanted())
        return sync(document)

    adapter.sync_default_parameter_set = observed
    client = TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="test-runtime", runtime_name="Test Runtime", lease_timeout_seconds=60.0,
                profile="real",
            ),
            mission_status=_mission_cache(),
            operation_status=_operation_cache(),
            configuration_adapter=adapter,
            px4_state_provider=_vehicle_provider(),
            arming_holds=holds,
        )
    )

    assert _sync(client).json()["result"]["ok"] is True
    assert seen == [{}]
    assert holds.fake_client.requests == []


def test_the_old_sync_hold_route_is_gone():
    client = _client(_SyncingServer())
    assert client.post("/cli/configuration/sync-hold", json={"hold": True}).status_code == 404

"""POST /cli/arming/hold: the CLI's lease holds (arming audit D4, D7).

Deploy, provision and the config sync file write hold arming through it; every
hold has its own owner and ends at its lease unless renewed.
"""

from fastapi import FastAPI
from fastapi.testclient import TestClient

from iii_drone_runtime.api.arming_lease import MAX_LEASE_S, register_arming_hold_route
from iii_drone_runtime.api.events import RuntimeEventLog

from arming_fakes import arming_holds, authority_status


def _client(holds):
    app = FastAPI()
    register_arming_hold_route(app, arming_holds=holds, event_log=RuntimeEventLog())
    return TestClient(app)


def _hold(client, name="deploy_dev", reason="iii deploy dev synchronizing the workspace", **extra):
    return client.post("/cli/arming/hold", json={"name": name, "reason": reason, "hold": True, **extra}).json()


def test_a_lease_hold_is_placed_renewed_and_released():
    holds = arming_holds()
    client = _client(holds)
    held = _hold(client, lease_s=300)
    assert held == {"authority": True, "held": True, "owner": "runtime_api/cli/deploy_dev/1", "lease_s": 300.0,
                    "detail": "held"}
    assert holds.wanted() == {"runtime_api/cli/deploy_dev/1": "iii deploy dev synchronizing the workspace"}
    renewed = _hold(client, owner=held["owner"], reason="iii deploy dev installing the Pi CLI", lease_s=120)
    assert renewed["owner"] == held["owner"] and renewed["detail"] == "renewed"
    assert holds.wanted() == {held["owner"]: "iii deploy dev installing the Pi CLI"}
    released = client.post("/cli/arming/hold", json={"owner": held["owner"], "hold": False}).json()
    assert released["held"] is False and released["detail"] == "released"
    assert holds.wanted() == {}


def test_two_cli_commands_never_release_each_others_hold():
    holds = arming_holds()
    client = _client(holds)
    first = _hold(client, name="deploy_dev")["owner"]
    second = _hold(client, name="config_sync", reason="iii config sync writing the living files")["owner"]
    client.post("/cli/arming/hold", json={"owner": first, "hold": False})
    assert list(holds.wanted()) == [second]


def test_a_lease_the_cli_never_releases_ends_and_a_renewal_takes_a_new_hold():
    holds = arming_holds()
    client = _client(holds)
    owner = _hold(client, lease_s=60)["owner"]
    holds.fake_clock.now += 60.0
    holds.handle_status(authority_status())  # the authority still reports
    holds.send_due()
    assert holds.wanted() == {}
    # The CLI renews after the lease ended: a new hold, a new owner.
    renewed = _hold(client, owner=owner, lease_s=60)
    assert renewed["held"] is True and renewed["owner"] != owner


def test_the_lease_is_bounded():
    holds = arming_holds()
    held = _hold(_client(holds), lease_s=10_000)
    assert held["lease_s"] == MAX_LEASE_S


def test_without_a_reachable_authority_nothing_is_held_and_the_reply_says_why():
    holds = arming_holds(reachable=False)
    held = _hold(_client(holds))
    assert held["authority"] is False and held["held"] is False and held["owner"] is None
    assert "arming authority" in held["detail"]
    assert holds.wanted() == {}


def test_bad_requests_are_refused():
    client = _client(arming_holds())
    assert client.post("/cli/arming/hold", json={"hold": True, "name": "Bad Name", "reason": "x"}).status_code == 400
    assert client.post("/cli/arming/hold", json={"hold": True, "name": "ok"}).status_code == 400
    assert client.post("/cli/arming/hold", json={"hold": False}).status_code == 400
    assert client.post("/cli/arming/hold", json={"hold": False, "owner": "system_daemon/lifecycle/1"}).status_code == 400
    assert client.post("/cli/arming/hold", json={"hold": True, "name": "ok", "reason": "x",
                                                  "lease_s": -1}).status_code == 400

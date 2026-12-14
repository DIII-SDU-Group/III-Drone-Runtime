"""The flight controller reboot in the Runtime API (``iii px4 reboot``)."""

from __future__ import annotations

from types import SimpleNamespace

from fastapi.testclient import TestClient

from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.px4_reboot import (
    BASELINE_APPLYING,
    DAEMON_UNAVAILABLE,
    VEHICLE_ARMED,
    VEHICLE_NOT_LANDED,
    VEHICLE_STATE_UNKNOWN,
    Px4Reboot,
)

from test_flight_data_monitor import _vehicle


class FakeDaemon:
    """The daemon's ``px4_reboot`` and ``px4_reboot_status`` as the client returns them."""

    def __init__(self, refusals=(), running=()):
        self.refusals = list(refusals)
        self.running = list(running)
        self.calls = []
        self.state = {"active": False, "state": "idle", "id": None}
        self.finish_after = 2
        self.final = "done"

    def px4_reboot(self, *, force=False, check=False):
        self.calls.append(("px4_reboot", force, check))
        remaining = [item for item in self.refusals if not (force and item["overridable"])]
        reply = {"refusals": list(self.refusals), "blocking": [item["code"] for item in remaining],
                 "iii_running": list(self.running), "px4_reboot": dict(self.state)}
        if check:
            return {"ok": True, "result": {"allowed": not remaining, **reply}}
        if remaining:
            return {"ok": False, "code": "PX4_REBOOT_REFUSED",
                    "error": "; ".join(item["reason"] for item in remaining), **reply}
        self.state = {"active": True, "state": "sending", "id": (self.state.get("id") or 0) + 1}
        return {"ok": True, "result": {"allowed": True, **reply, "px4_reboot": dict(self.state)}}

    def px4_reboot_status(self):
        self.calls.append(("px4_reboot_status",))
        if self.state["active"]:
            self.finish_after -= 1
            if self.finish_after <= 0:
                self.state = {**self.state, "active": False, "state": self.final, "seconds": 11.0,
                              "error": None if self.final == "done" else "PX4's heartbeat did not return"}
        return dict(self.state)


III = {"code": "III_RUNNING", "reason": "III's flight stack is running (2: a, b)", "resolve": "stop III",
       "overridable": False}
UNKNOWN = {"code": "VEHICLE_STATE_UNKNOWN", "reason": "PX4 has not reported its armed state yet",
           "resolve": "wait", "overridable": True}


def _reboot(daemon, *, vehicle=None, applying=False):
    return Px4Reboot(daemon=daemon, vehicle_reason=lambda: vehicle, baseline_applying=lambda: applying,
                     sleep=lambda _s: None)


def test_state_reports_every_refusal_without_rebooting():
    daemon = FakeDaemon(refusals=[III], running=["a", "b"])
    state = _reboot(daemon, vehicle="vehicle state stale", applying=True).state()
    assert state["allowed"] is False
    assert [item["code"] for item in state["refusals"]] == [VEHICLE_STATE_UNKNOWN, BASELINE_APPLYING, "III_RUNNING"]
    assert state["iii_running"] == ["a", "b"]
    assert daemon.calls == [("px4_reboot", False, True)]


def test_a_clean_request_is_forwarded_and_followed():
    daemon = FakeDaemon()
    reboot = _reboot(daemon)
    reply = reboot.request()
    assert reply["accepted"] is True and reply["px4_reboot"]["state"] == "sending"
    assert daemon.calls == [("px4_reboot", False, False)]
    assert reboot.active_reason() is not None
    assert reboot.status()["state"] == "done"


def test_the_runtime_vehicle_gate_refuses_and_force_overrides_only_an_unread_state():
    for reason, code in (("vehicle is armed", VEHICLE_ARMED), ("vehicle is in flight", VEHICLE_NOT_LANDED)):
        daemon = FakeDaemon()
        reply = _reboot(daemon, vehicle=reason).request(force=True)
        assert reply["accepted"] is False and reply["blocking"] == [code]
        assert ("px4_reboot", True, False) not in daemon.calls

    daemon = FakeDaemon(refusals=[UNKNOWN])
    refused = _reboot(daemon, vehicle="vehicle state unknown").request()
    assert refused["accepted"] is False
    assert refused["blocking"] == [VEHICLE_STATE_UNKNOWN, "VEHICLE_STATE_UNKNOWN"]
    forced = _reboot(daemon, vehicle="vehicle state unknown").request(force=True)
    assert forced["accepted"] is True and daemon.calls[-1] == ("px4_reboot", True, False)


def test_the_daemons_refusal_comes_through_with_its_reasons():
    daemon = FakeDaemon(refusals=[III], running=["a", "b"])
    reply = _reboot(daemon).request()
    assert reply["accepted"] is False and reply["blocking"] == ["III_RUNNING"]
    assert "III's flight stack is running" in reply["message"]


def test_an_older_or_silent_daemon_is_a_refusal():
    class Old:
        def px4_reboot(self, **_):
            raise RuntimeError("Unknown command: px4_reboot")

    reply = _reboot(Old()).request()
    assert reply["accepted"] is False and reply["blocking"] == [DAEMON_UNAVAILABLE]
    assert "Unknown command" in reply["message"]
    assert _reboot(object()).status()["state"] == "unavailable"


def test_a_baseline_apply_reboots_through_the_same_path_and_waits():
    daemon = FakeDaemon()
    outcome = _reboot(daemon, applying=True).reboot_and_wait()
    assert outcome["rebooted"] is True and outcome["status"]["seconds"] == 11.0

    daemon = FakeDaemon(refusals=[III], running=["a"])
    outcome = _reboot(daemon, applying=True).reboot_and_wait()
    assert outcome == {"rebooted": False, "refused": True, "reason": III["reason"], "refusals": [III]}

    daemon = FakeDaemon()
    daemon.final = "failed"
    outcome = _reboot(daemon).reboot_and_wait()
    assert outcome["rebooted"] is False and outcome["refused"] is False
    assert "heartbeat did not return" in outcome["reason"]


def _app(daemon, *, baseline=None):
    return TestClient(create_app(
        settings=RuntimeApiSettings(runtime_id="t", runtime_name="T", profile="opti_track"),
        px4_reboot=Px4Reboot(daemon=daemon, vehicle_reason=lambda: None, sleep=lambda _s: None),
        px4_parameter_baseline=baseline,
        px4_state_provider=SimpleNamespace(state=_vehicle, dangerous_command_rejection_reason=lambda: None),
    ))


def test_the_cli_endpoints():
    daemon = FakeDaemon(refusals=[III], running=["a"])
    client = _app(daemon)
    state = client.get("/cli/px4/reboot").json()
    assert state["allowed"] is False and state["blocking"] == ["III_RUNNING"]
    refused = client.post("/cli/px4/reboot", json={}).json()
    assert refused["accepted"] is False and refused["refusals"] == [III]

    daemon.refusals = []
    accepted = client.post("/cli/px4/reboot", json={"force": False}).json()
    assert accepted["accepted"] is True
    assert client.get("/cli/px4/reboot/status").json()["px4_reboot"]["state"] in ("sending", "done")
    schema = client.get("/openapi.json").json()
    assert {"/cli/px4/reboot", "/cli/px4/reboot/status"} <= set(schema["paths"])


def test_a_baseline_apply_waits_while_the_flight_controller_reboots():
    class Baseline:
        applied = 0

        def apply(self):
            Baseline.applied += 1
            return {"changed": [], "rebooted": False, "matches": True}

        def state(self):
            return {"matches": True}

        def rejection_reason(self):
            return None

    daemon = FakeDaemon()
    daemon.finish_after = 100
    client = _app(daemon, baseline=Baseline())
    assert client.post("/cli/px4/reboot", json={}).json()["accepted"] is True
    refused = client.post("/cli/px4/parameter-baseline/apply").json()
    assert refused["accepted"] is False and "rebooting" in refused["message"]
    assert Baseline.applied == 0

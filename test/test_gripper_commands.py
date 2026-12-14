"""The gripper's states, the Runtime's Open check and the GUI's operator
override (api.payload): mission trees, the MCP and the CLI meet the gates; the
GUI's Open and Close (operator_override) always reach the charger/gripper node,
which then skips its own OPEN gate."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
from types import SimpleNamespace
import uuid

import pytest
from fastapi.testclient import TestClient

from iii_drone_contracts import CommandId
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.cable_hold import CableHoldInputs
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
from iii_drone_runtime.api.safety import VehicleSafetyState

from test_flight_data_monitor import _vehicle
from test_cable_hold import _awareness, _mission, _mode, _payload

SAFE = VehicleSafetyState(known=True, fresh=True, armed=False, in_air=False)
ARMED_IN_FLIGHT = VehicleSafetyState(known=True, fresh=True, armed=True, in_air=True)
OPEN_ID = CommandId.PAYLOAD_GRIPPER_OPEN.value
CLOSE_ID = CommandId.PAYLOAD_GRIPPER_CLOSE.value
OVERRIDE = {"operator_override": True}


class Clock:
    def __init__(self):
        self.now = datetime(2026, 12, 4, 10, 0, tzinfo=timezone.utc)

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += timedelta(seconds=seconds)


class Gripper:
    """The charger/gripper node's service as the Runtime calls it."""

    def __init__(self, reply=None):
        self.commands: list[tuple[str, bool]] = []
        self.reply = reply or {"success": True, "response_code": 0, "message": ""}

    def command(self, command, *, operator_override=False):
        self.commands.append((command, operator_override))
        message = self.reply.get("message", "")
        if operator_override and command == "open" and self.reply.get("success") and not message:
            message = ("OPEN sent as an operator override (GUI); overrode: the board reports the gripper CLOSED "
                       "(latched) and PX4 reports the aircraft disarmed")
        return {**self.reply, "message": message, "service_name": "/payload/charger_gripper/gripper_command"}


def _operation_state(active):
    return SimpleNamespace(latest={"operation_active": active}, active_operation_id="hover" if active else None)


def _app(profile="real", *, gripper_status=None, on_cable=None, mission_active=False, vehicle=None, gripper=None,
         clock=None):
    payload = _payload(gripper_status, clock=clock)
    awareness = _awareness(3 if on_cable else 2) if on_cable is not None else DroneAwarenessCache()
    mission = (_mission([_mode("cable_charging", active=True)], active=True) if mission_active
               else MissionStatusCache())
    extra = {}
    if not mission_active:
        # A live PX4 state in Hold would end the mission (reconcile_mission_activity).
        vehicle = vehicle or _vehicle()
        extra["px4_state_provider"] = SimpleNamespace(state=lambda: vehicle,
                                                      dangerous_command_rejection_reason=lambda: None)
    client = TestClient(create_app(
        settings=RuntimeApiSettings(runtime_id="t", runtime_name="T", profile=profile),
        payload_status=payload,
        drone_awareness=awareness,
        mission_status=mission,
        gripper_service=gripper or Gripper(),
        **extra,
    ))
    client.payload = payload
    return client


def _command(client, command_id, parameters=None, *, path="/commands/actions/start"):
    return client.post(path, json={
        "request_id": f"r-{command_id}-{uuid.uuid4()}", "command_id": command_id, "parameters": parameters or {},
    }).json()


def _headers(client):
    token = client.post("/session/login", json={}).json()["session_token"]
    return {"Authorization": f"Bearer {token}"}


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
    cache.cable_hold_provider = lambda: None
    cache.handle_gripper_commanded(_commanded(2, "Open refused: the gripper reports CLOSED"))
    clock.advance(0.5)
    state = cache.state(permission=PayloadPermission(True, []))
    latest = state.latest
    assert {
        "gripper_status_age_s", "gripper_commanded", "gripper_commanded_age_s", "gripper_state",
        "gripper_state_label", "gripper_last_refusal_reason", "cable_hold_reason",
        "gripper_status", "gripper_status_label", "battery_voltage", "charging_power", "charger_operating_mode",
        "charger_operating_mode_label", "charger_status", "charger_status_label", "permissions",
    } == set(latest)
    assert latest["gripper_status"] == 0 and latest["gripper_status_label"] == "open"
    assert latest["gripper_status_age_s"] == 0.5
    assert latest["gripper_commanded"] == "close" and latest["gripper_commanded_age_s"] == 0.5
    assert latest["gripper_state"] == "armed"
    assert latest["gripper_last_refusal_reason"] == "Open refused: the gripper reports CLOSED"
    assert latest["cable_hold_reason"] is None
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


# -- Open without the override (every client but the GUI) ------------------------------------------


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


@pytest.mark.parametrize("profile", ["sim", "real", "hil"])
@pytest.mark.parametrize("board", [1, None])
def test_open_without_the_override_is_refused_disarmed_with_the_board_closed_or_unknown(profile, board):
    gripper = Gripper()
    client = _app(profile, gripper_status=board, gripper=gripper)
    for parameters in (None, {"operator_override": False}):
        response = _command(client, OPEN_ID, parameters)
        assert response["accepted"] is False
        assert response["rejection"]["code"] == "forbidden" and response["rejection"]["retryable"] is False
        assert response["message"].startswith("Open refused:") and "--bench" in response["message"]
    assert gripper.commands == []


def test_open_is_refused_on_a_stale_open_frame():
    clock = Clock()
    gripper = Gripper()
    client = _app("real", gripper_status=0, gripper=gripper, clock=clock)
    clock.advance(3.0)
    assert _command(client, OPEN_ID)["accepted"] is False and gripper.commands == []


def test_open_goes_to_the_node_with_a_fresh_open_board():
    gripper = Gripper()
    client = _app("real", gripper_status=0, gripper=gripper)
    assert _command(client, OPEN_ID)["accepted"] is True and gripper.commands == [("open", False)]


def test_open_goes_to_the_node_armed_in_flight_even_with_the_board_closed():
    gripper = Gripper()
    client = _app("real", gripper_status=1, gripper=gripper, vehicle=_vehicle(armed=True, in_air=True))
    assert _command(client, OPEN_ID)["accepted"] is True and gripper.commands == [("open", False)]


@pytest.mark.parametrize("board", [0, 1, None])
def test_close_is_never_refused_by_the_open_check(board):
    gripper = Gripper()
    client = _app("real", gripper_status=board, gripper=gripper, on_cable=True)
    assert _command(client, CLOSE_ID)["accepted"] is True and gripper.commands == [("close", False)]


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
    response = _command(client, OPEN_ID)
    assert response["accepted"] is False and gripper.commands == [("open", False)]
    assert response["rejection"]["code"] == error and response["rejection"]["retryable"] is retryable
    assert response["message"].startswith(text)
    assert response["result"]["gripper"]["response_code"] == code


def test_a_close_the_node_cannot_send_is_an_error_with_its_message():
    gripper = Gripper({"success": False, "response_code": 2, "message": "board link down"})
    response = _command(_app("real", gripper_status=1, gripper=gripper), CLOSE_ID)
    assert response["accepted"] is False
    assert response["message"] == "Close failed: the gripper node reported an error: board link down"


def test_without_the_override_the_mission_rule_still_comes_first_for_both_commands():
    gripper = Gripper()
    handlers = PayloadCommandHandlers(
        status_cache=_payload(0),
        permission_gate=SimpleNamespace(gripper_permission=lambda: PayloadPermission(False, ["in Mission mode"])),
        gripper_service=gripper,
        event_log=SimpleNamespace(record_command_decision=lambda **_: None),
        open_precheck=lambda: None,
    )
    for command_id in (OPEN_ID, CLOSE_ID):
        response = handlers.handle(SimpleNamespace(command_id=command_id, request_id="r", client_label=None))
        assert response.accepted is False and response.message == "in Mission mode"
    assert gripper.commands == []


def test_the_ros_adapter_carries_the_nodes_message_and_the_override(monkeypatch):
    requests = []

    class Client:
        def wait_for_service(self, timeout_sec):
            return True

        def call_async(self, request):
            requests.append(request)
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
    adapter = RosGripperServiceAdapter(node_provider=lambda: object())
    reply = adapter.command("open")
    assert reply == {"success": False, "response_code": 4, "message": "board reports CLOSED and PX4 landed",
                     "service_name": "/payload/charger_gripper/gripper_command"}
    adapter.command("open", operator_override=True)
    assert [request.operator_override for request in requests] == [False, True]


# -- the GUI's operator override ------------------------------------------------------------------


@pytest.mark.parametrize("profile", ["sim", "hil", "real"])
def test_the_guis_open_reaches_the_node_disarmed_with_the_board_closed_on_the_cable(profile):
    gripper = Gripper()
    client = _app(profile, gripper_status=1, on_cable=True, gripper=gripper)
    response = _command(client, OPEN_ID, OVERRIDE)
    assert response["accepted"] is True, response
    assert gripper.commands == [("open", True)]
    assert response["message"].startswith("OPEN sent as an operator override (GUI)")
    events = client.get("/events/recent", headers=_headers(client)).json()
    decision = [event for event in events if event.get("command_id") == OPEN_ID][-1]
    assert decision["details"]["accepted"] is True and decision["details"]["operator_override"] is True
    assert decision["details"]["overridden"] == [
        "Open refused: the gripper reports CLOSED and the aircraft is not armed in flight. The gripper opens only "
        "in flight with upward thrust (on the bench: iii payload gripper open --bench)."
    ]


@pytest.mark.parametrize("command_id", [OPEN_ID, CLOSE_ID])
def test_the_guis_commands_go_past_the_mission_and_custom_operation_rules(command_id):
    gripper = Gripper()
    client = _app("real", gripper_status=1, on_cable=True, mission_active=True, gripper=gripper)
    refused = _command(client, command_id)
    assert refused["accepted"] is False and "Mission mode" in refused["message"]
    accepted = _command(client, command_id, OVERRIDE)
    assert accepted["accepted"] is True, accepted
    assert gripper.commands == [(command_id.rsplit(".", 1)[-1], True)]


def test_the_override_goes_past_an_active_custom_operation_and_names_what_it_overrode():
    gripper = Gripper()
    events = []
    handlers = PayloadCommandHandlers(
        status_cache=_payload(1),
        permission_gate=SimpleNamespace(
            gripper_permission=lambda: PayloadPermission(
                False, ["gripper commands are disabled while a custom operation action is active"]),
            operator_override_permission=lambda: PayloadPermission(True, []),
        ),
        gripper_service=gripper,
        event_log=SimpleNamespace(record_command_decision=lambda **kwargs: events.append(kwargs)),
        open_precheck=lambda: "Open refused: the gripper reports CLOSED",
    )
    request = SimpleNamespace(command_id=OPEN_ID, request_id="r", client_label="gui", parameters=OVERRIDE)
    response = handlers.handle(request)
    assert response.accepted is True and gripper.commands == [("open", True)]
    assert events[-1]["accepted"] is True
    assert events[-1]["details"]["overridden"] == [
        "gripper commands are disabled while a custom operation action is active",
        "Open refused: the gripper reports CLOSED",
    ]
    assert events[-1]["reason"].startswith("operator override (GUI); overrode: gripper commands are disabled")


def test_the_override_still_meets_the_profiles_payload_restriction():
    gripper = Gripper()
    handlers = PayloadCommandHandlers(
        status_cache=_payload(1),
        permission_gate=SimpleNamespace(
            gripper_permission=lambda: PayloadPermission(False, ["no payload on opti_track"]),
            operator_override_permission=lambda: PayloadPermission(False, ["no payload on opti_track"]),
        ),
        gripper_service=gripper,
        event_log=SimpleNamespace(record_command_decision=lambda **_: None),
    )
    response = handlers.handle(SimpleNamespace(command_id=OPEN_ID, request_id="r", client_label=None,
                                               parameters=OVERRIDE))
    assert response.accepted is False and response.message == "no payload on opti_track"
    assert gripper.commands == []


def test_a_node_failure_under_the_override_is_reported():
    gripper = Gripper({"success": False, "response_code": 2, "message": "operator OPEN not sent: the link is down"})
    response = _command(_app("real", gripper_status=1, gripper=gripper), OPEN_ID, OVERRIDE)
    assert response["accepted"] is False and gripper.commands == [("open", True)]
    assert response["message"] == ("Open failed: the gripper node reported an error: operator OPEN not sent: the "
                                   "link is down")


@pytest.mark.parametrize("parameters", [{"operator_override": "true"}, {"operator_override": 1}, {"bench": True}])
def test_gripper_parameters_are_validated(parameters):
    gripper = Gripper()
    response = _command(_app("real", gripper_status=0, gripper=gripper), OPEN_ID, parameters)
    assert response["accepted"] is False and response["rejection"]["code"] == "invalid_request"
    assert response["message"].startswith("invalid gripper command parameters")
    assert gripper.commands == []


@pytest.mark.parametrize("command_id", [OPEN_ID, CLOSE_ID])
def test_the_cli_path_refuses_the_override(command_id):
    gripper = Gripper()
    client = _app("real", gripper_status=1, on_cable=True, gripper=gripper)
    reply = client.post("/cli/commands", json={
        "request_id": f"cli-{uuid.uuid4()}", "command_id": command_id, "client_label": "remote-cli",
        "parameters": OVERRIDE,
    }).json()
    assert reply["accepted"] is False and reply["rejection"]["code"] == "forbidden"
    assert "GUI's alone" in reply["message"]
    assert gripper.commands == []
    # Without the override the CLI path meets the same gates as before.
    plain = client.post("/cli/commands", json={
        "request_id": f"cli-{uuid.uuid4()}", "command_id": OPEN_ID, "parameters": {},
    }).json()
    assert plain["accepted"] is False and plain["message"].startswith("Open refused:")
    assert gripper.commands == []

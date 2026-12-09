"""The Runtime's holds at III's arming authority: the pre-arm gates become
holds, so PX4 denies RC and QGroundControl arming for them too, and the
Runtime keeps refusing its own arming with the same text."""

from types import SimpleNamespace

from iii_drone_contracts import CommandId

from iii_drone_runtime.api.arming_holds import (
    CLOCK_NOT_SETTLED,
    CUSTOM_OPERATION_SELECTED,
    OP_HOLD,
    OP_RELEASE,
    RuntimeArmingHolds,
)
from iii_drone_runtime.api.clock_sync import parse_chronyc_tracking

from test_clock_sync import UNSYNCED
from test_flight_commands import _gate, _vehicle

CUSTOM_OPERATION_TEXT = (
    "Custom Operation is still selected from the last flight; select Hold (iii px4 hold) before arming"
)


class _Future:
    def __init__(self, response):
        self.response = response

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self.response


class _Client:
    def __init__(self, ready=True):
        self.ready = ready
        self.requests = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append((request.op, request.owner, request.reason, request.ttl_s))
        return _Future(SimpleNamespace(accepted=True, message=""))


class _Request:
    pass


def _holds(client, clock):
    holds = RuntimeArmingHolds(node_provider=lambda: object(), clock=clock, client_factory=lambda node: client)
    holds._request_type = _Request
    return holds


class _Clock:
    def __init__(self):
        self.now = 10.0

    def __call__(self):
        return self.now


def _status(owners, *, registered=True):
    return SimpleNamespace(
        px4_registered=registered,
        px4_detail="registered with PX4",
        arming_denied=bool(owners),
        holds=[SimpleNamespace(owner=owner, reason=reason, reported_to_px4=True, expires_in_s=8.0)
               for owner, reason in owners],
    )


def test_the_pre_arm_gates_are_holds_with_the_runtimes_own_text():
    gate = _gate(vehicle=_vehicle(armed=False, in_air=False, nav_state="custom_operation"))
    gate.clock_state_provider = lambda: parse_chronyc_tracking(UNSYNCED)
    reasons = gate.arming_hold_reasons()
    assert reasons[CUSTOM_OPERATION_SELECTED] == CUSTOM_OPERATION_TEXT
    assert reasons[CLOCK_NOT_SETTLED].startswith("onboard clock is not settled")
    # The Runtime's own refusal keeps the same text.
    arm = gate.disabled_reasons(CommandId.PX4_ARM.value)
    assert CUSTOM_OPERATION_TEXT in arm and reasons[CLOCK_NOT_SETTLED] in arm
    # Nothing to hold on a settled clock in Hold.
    assert _gate(vehicle=_vehicle(armed=False, in_air=False)).arming_hold_reasons() == {}


def test_the_gate_holds_follow_the_gates_and_are_refreshed():
    clock, client = _Clock(), _Client()
    holds = _holds(client, clock)
    holds.set_gate_holds({CUSTOM_OPERATION_SELECTED: CUSTOM_OPERATION_TEXT})
    assert client.requests == [(OP_HOLD, "runtime_api/custom_operation_selected", CUSTOM_OPERATION_TEXT, 10.0)]
    holds.set_gate_holds({CUSTOM_OPERATION_SELECTED: CUSTOM_OPERATION_TEXT})
    holds.send_due()
    assert len(client.requests) == 1  # not due yet
    clock.now += 3.0
    holds.send_due()
    assert len(client.requests) == 2  # refreshed before its 10 s ttl ends
    # Hold selected on the RC: the gate clears and the hold is released.
    holds.set_gate_holds({})
    assert client.requests[-1][:2] == (OP_RELEASE, "runtime_api/custom_operation_selected")
    assert holds.wanted() == {}


def test_holds_wait_for_the_authority_and_a_lost_hold_is_sent_again():
    clock, client = _Clock(), _Client(ready=False)
    holds = _holds(client, clock)
    holds.set_gate_holds({CLOCK_NOT_SETTLED: "onboard clock is not settled: no NTP"})
    assert client.requests == []  # no authority yet: kept
    client.ready = True
    holds.send_due()
    assert [r[0] for r in client.requests] == [OP_HOLD]
    # The authority restarted and lists no hold of ours: sent again at once.
    clock.now += 2.0
    holds.handle_status(_status([]))
    holds.send_due()
    assert [r[0] for r in client.requests] == [OP_HOLD, OP_HOLD]


def test_writes_hold_arming_while_they_run():
    clock, client = _Clock(), _Client()
    holds = _holds(client, clock)
    with holds.holding("px4_parameter_baseline", "PX4 parameter baseline being written"):
        assert holds.wanted() == {"runtime_api/px4_parameter_baseline": "PX4 parameter baseline being written"}
    assert [r[:2] for r in client.requests] == [
        (OP_HOLD, "runtime_api/px4_parameter_baseline"),
        (OP_RELEASE, "runtime_api/px4_parameter_baseline"),
    ]


def test_other_owners_holds_explain_the_arm_permission():
    clock, client = _Clock(), _Client()
    holds = _holds(client, clock)
    holds.handle_status(_status([
        ("system_daemon/px4_log_download", "PX4 log download running"),
        ("runtime_api/clock_not_settled", "onboard clock is not settled: no NTP"),
    ]))
    assert holds.other_holds() == ["arming held by system_daemon/px4_log_download: PX4 log download running"]
    gate = _gate(vehicle=_vehicle(armed=False, in_air=False))
    gate.other_arming_holds_provider = holds.other_holds
    assert gate.disabled_reasons(CommandId.PX4_ARM.value) == [
        "arming held by system_daemon/px4_log_download: PX4 log download running"
    ]
    # A stale status says nothing.
    clock.now += 10.0
    assert holds.other_holds() == [] and holds.authority() is None

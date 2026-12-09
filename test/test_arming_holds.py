"""The Runtime's holds at III's arming authority: the pre-arm gates become
holds, so PX4 denies RC and QGroundControl arming for them too, and the
Runtime keeps refusing its own arming with the same text."""

import logging
from types import SimpleNamespace

import pytest

from iii_drone_contracts import CommandId

from iii_drone_runtime.api.arming_holds import (
    CLOCK_NOT_SETTLED,
    CUSTOM_OPERATION_SELECTED,
    OP_HOLD,
    OP_RELEASE,
    ArmingHoldUnavailable,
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


def test_custom_operation_in_flight_holds_nothing():
    # Armed, Custom Operation is a flight mode: a hold would fail PX4's
    # arming checks in flight and block the next in-air mission start.
    clock, client = _Clock(), _Client()
    holds = _holds(client, clock)
    flying = _gate(vehicle=_vehicle(armed=True, in_air=True, nav_state="custom_operation"))
    assert flying.arming_hold_reasons() == {}
    holds.set_gate_holds(flying.arming_hold_reasons())
    assert client.requests == []


def test_the_hold_is_released_once_custom_operation_is_left_on_the_ground():
    clock, client = _Clock(), _Client()
    holds = _holds(client, clock)
    landed = _gate(vehicle=_vehicle(armed=False, in_air=False, nav_state="custom_operation"))
    holds.set_gate_holds(landed.arming_hold_reasons())
    assert client.requests == [(OP_HOLD, "runtime_api/custom_operation_selected", CUSTOM_OPERATION_TEXT, 10.0)]
    # Hold selected: the next sync releases it at once, not at its ttl.
    in_hold = _gate(vehicle=_vehicle(armed=False, in_air=False, nav_state="hold"))
    holds.set_gate_holds(in_hold.arming_hold_reasons())
    assert client.requests[-1] == (OP_RELEASE, "runtime_api/custom_operation_selected", "", 0.0)
    assert holds.wanted() == {}
    # Armed again (in flight) in Custom Operation: no new hold.
    holds.set_gate_holds(_gate(vehicle=_vehicle(nav_state="custom_operation")).arming_hold_reasons())
    assert len(client.requests) == 2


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
    holds.handle_status(_status([]))
    with holds.holding("px4_parameter_baseline", "PX4 parameter baseline being written", timeout_s=300.0) as owner:
        assert owner == "runtime_api/px4_parameter_baseline/1"
        assert holds.wanted() == {owner: "PX4 parameter baseline being written"}
    assert [r[:2] for r in client.requests] == [(OP_HOLD, owner), (OP_RELEASE, owner)]


def test_overlapping_operations_never_release_each_others_hold():
    """The defect of a shared name: the first to finish released the other's hold."""
    clock, client = _Clock(), _Client()
    holds = _holds(client, clock)
    holds.handle_status(_status([]))
    with holds.holding("configuration_write", "first", timeout_s=30.0) as first:
        with holds.holding("configuration_write", "second", timeout_s=30.0) as second:
            assert first != second
        # The second ended; the first still holds.
        assert holds.wanted() == {first: "first"}
    assert holds.wanted() == {}


class _Records(logging.Handler):
    """The hold client's log lines (its logger may not propagate to pytest's)."""

    def __init__(self):
        super().__init__(logging.WARNING)
        self.lines = []

    def emit(self, record):
        self.lines.append(record.getMessage())

    @property
    def text(self):
        return "\n".join(self.lines)

    def clear(self):
        self.lines = []


@pytest.fixture
def records():
    handler = _Records()
    logger = logging.getLogger("iii_drone_runtime.arming_holds")
    logger.addHandler(handler)
    yield handler
    logger.removeHandler(handler)


def test_an_operation_hold_ends_at_its_timeout(records):
    """D7: a hung operation does not keep the aircraft on the ground."""
    clock, client = _Clock(), _Client()
    holds = _holds(client, clock)
    owner = holds.acquire("px4_parameter_baseline", "PX4 parameter baseline being written", 300.0)
    clock.now += 299.0
    holds.send_due()
    assert owner in holds.wanted()
    clock.now += 1.0
    holds.send_due()
    assert owner not in holds.wanted()
    assert client.requests[-1][:2] == (OP_RELEASE, owner)
    assert f"the arming hold {owner} (PX4 parameter baseline being written) ended at its operation's timeout" \
        in records.text
    # The gate holds have no timeout.
    holds.set_gate_holds({CLOCK_NOT_SETTLED: "onboard clock is not settled: no NTP"})
    clock.now += 3600.0
    holds.send_due()
    assert "runtime_api/clock_not_settled" in holds.wanted()


def test_an_unreachable_authority_is_reported_logged_and_refuses_a_required_hold(records):
    """The safety finding: pre-arm holds silently not sent. Now: status, WARN, refusal."""
    clock, client = _Clock(), _Client(ready=False)
    holds = _holds(client, clock)
    assert holds.unreachable() == "III's arming authority has not reported (it runs while III is booted)"
    holds.handle_status(_status([]))
    assert holds.unreachable() == "III's arming authority's hold service is not available"
    holds.set_gate_holds({CLOCK_NOT_SETTLED: "onboard clock is not settled: no NTP"})
    holds.send_due()
    assert records.text.count("arming is NOT held for runtime_api/clock_not_settled") == 1
    state = holds.state()
    assert state["reachable"] is False and state["unsent_for_s"] == 0.0
    # An operation that needs the hold does not run unheld.
    ran = []
    try:
        with holds.holding("px4_parameter_baseline", "PX4 parameter baseline being written", timeout_s=300.0,
                           required=True):
            ran.append(True)
    except ArmingHoldUnavailable as exc:
        assert "arming cannot be held for PX4 parameter baseline being written" in str(exc)
    assert ran == []
    # Back: logged once (INFO), and the holds go out.
    records.clear()
    records.setLevel(logging.INFO)
    logger = logging.getLogger("iii_drone_runtime.arming_holds")
    level = logger.level
    logger.setLevel(logging.INFO)
    try:
        client.ready = True
        holds.send_due()
    finally:
        logger.setLevel(level)
    assert "reachable again" in records.text
    assert holds.state()["reachable"] is True
    assert client.requests[-1][:2] == (OP_HOLD, "runtime_api/clock_not_settled")
    # A status that stops arriving is unreachable too.
    clock.now += 10.0
    assert holds.unreachable() == "III's arming authority has not reported for 10 s"


def test_other_owners_holds_explain_the_arm_permission():
    clock, client = _Clock(), _Client()
    holds = _holds(client, clock)
    holds.handle_status(_status([
        ("system_daemon/px4_log_download", "PX4 log download running"),
        ("runtime_api/clock_not_settled", "onboard clock is not settled: no NTP"),
        ("runtime_api/cli/deploy_dev/1", "iii deploy dev synchronizing the workspace"),
    ]))
    # The gate holds carry the gate's own text; every other hold is listed,
    # the Runtime's own operation holds included.
    assert holds.other_holds() == [
        "arming held by system_daemon/px4_log_download: PX4 log download running",
        "arming held by runtime_api/cli/deploy_dev/1: iii deploy dev synchronizing the workspace",
    ]
    gate = _gate(vehicle=_vehicle(armed=False, in_air=False))
    gate.other_arming_holds_provider = holds.other_holds
    assert gate.disabled_reasons(CommandId.PX4_ARM.value) == holds.other_holds()
    # A stale status says nothing.
    clock.now += 10.0
    assert holds.other_holds() == [] and holds.authority() is None


# -- logging: an unreachable authority, refusals and call failures (logging audit R6-R8)


class _RefusingClient(_Client):
    def __init__(self, ready=True):
        super().__init__(ready)
        self.response = SimpleNamespace(accepted=False, message="owner not allowed")
        self.raise_exc = None

    def call_async(self, request):
        self.requests.append((request.op, request.owner, request.reason, request.ttl_s))
        client = self

        class _F(_Future):
            def result(self):
                if client.raise_exc is not None:
                    raise client.raise_exc
                return client.response

        return _F(None)


def test_unreachable_authority_with_wanted_holds_warns_once_and_logs_recovery(caplog, monkeypatch):
    # ROS's launch logger class (launch_testing plugin) does not propagate.
    monkeypatch.setattr(logging.getLogger("iii_drone_runtime.arming_holds"), "propagate", True)
    caplog.set_level("INFO", logger="iii_drone_runtime.arming_holds")
    clock = _Clock()
    client = _Client(ready=False)
    holds = _holds(client, clock)
    holds.send_due()  # no wanted holds: nothing to say
    assert not caplog.records
    holds.hold(CLOCK_NOT_SETTLED, "clock not settled")
    clock.now += 5.0
    holds.send_due()
    warnings = [r for r in caplog.records if r.levelname == "WARNING"]
    assert len(warnings) == 1
    assert "1 wanted hold(s) not sent, arming is NOT held for runtime_api/clock_not_settled" in warnings[0].getMessage()
    assert "PX4 does not deny arming for them" in warnings[0].getMessage()
    holds.send_due()  # still unreachable: said once
    assert len([r for r in caplog.records if r.levelname == "WARNING"]) == 1
    client.ready = True
    holds.send_due()
    infos = [r.getMessage() for r in caplog.records if r.levelname == "INFO"]
    assert len(infos) == 1
    assert infos[0].startswith("III's arming authority is reachable again after ")
    assert infos[0].endswith(": sending 1 hold(s)")
    assert client.requests[-1][1] == "runtime_api/clock_not_settled"


def test_refusals_and_call_failures_are_logged_once_per_text_and_recovery_once(caplog, monkeypatch):
    # ROS's launch logger class (launch_testing plugin) does not propagate.
    monkeypatch.setattr(logging.getLogger("iii_drone_runtime.arming_holds"), "propagate", True)
    caplog.set_level("INFO", logger="iii_drone_runtime.arming_holds")
    clock = _Clock()
    client = _RefusingClient()
    holds = _holds(client, clock)
    holds.hold(CLOCK_NOT_SETTLED, "clock not settled")
    for _ in range(3):
        clock.now += 5.0
        holds.send_due()
    refusals = [r.getMessage() for r in caplog.records if r.levelname == "WARNING"]
    assert refusals == ["the arming authority refused runtime_api/clock_not_settled: owner not allowed"]
    client.raise_exc = RuntimeError("executor gone")
    for _ in range(2):
        clock.now += 5.0
        holds.send_due()
    failures = [r.getMessage() for r in caplog.records if "call for" in r.getMessage()]
    assert failures == ["arming hold call for runtime_api/clock_not_settled failed: executor gone"]
    client.raise_exc = None
    client.response = SimpleNamespace(accepted=True, message="")
    for _ in range(2):
        clock.now += 5.0
        holds.send_due()
    recovered = [r.getMessage() for r in caplog.records if "accepted" in r.getMessage()]
    assert recovered == ["the arming authority accepted runtime_api/clock_not_settled again"]

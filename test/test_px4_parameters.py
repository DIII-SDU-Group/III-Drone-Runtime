"""The flight controller's parameters against the profile's PX4 baseline."""

from __future__ import annotations

import asyncio
from pathlib import Path
from types import SimpleNamespace

import pytest

from iii_drone_contracts import ActionStartResponse, CommandId, CommandRequest
from iii_drone_runtime.api.events import RuntimeEventLog
from iii_drone_runtime.api.px4_parameters import Px4ParameterBaseline
from iii_drone_runtime.api.runtime_commands import (
    PX4_BASELINE_GATED_COMMANDS,
    RuntimeCommandHandlers,
)

BASELINE = """# MAV ID\tCOMPONENT ID\tPARAM NAME\tVALUE\tTYPE
1\t1\tUXRCE_DDS_PRT\t8888\t6
1\t1\tUXRCE_DDS_DOM_ID\t42\t6
1\t1\tEKF2_EV_DELAY\t30.0\t9
1\t1\tEKF2_EVP_NOISE\t0.05\t9
"""
MATCHING = {"UXRCE_DDS_PRT": 8888, "UXRCE_DDS_DOM_ID": 42, "EKF2_EV_DELAY": 30.0,
            "EKF2_EVP_NOISE": 0.05000000074505806}


class _FlightController:
    """A PX4 seen through the adapter: parameters, a link, and a reboot."""

    def __init__(self, parameters, *, connected=True, keeps=True, mission_items=0, mission_readable=True):
        self.mission_items = mission_items
        self.mission_readable = mission_readable
        self.parameters = dict(parameters)
        self.connected = connected
        self.keeps = keeps
        self.saved = dict(parameters)
        self.writes: list[tuple[str, object]] = []
        self.reboots = 0
        self._status_reads_until_back = 0

    def run_blocking(self, operation):
        return asyncio.run(operation(self))

    def status(self):
        if self._status_reads_until_back > 0:
            self._status_reads_until_back -= 1
            return SimpleNamespace(connected=False)
        return SimpleNamespace(connected=self.connected)

    async def read_parameters(self, names):
        if not self.connected:
            raise RuntimeError("PX4 command transport is not connected")
        return {name: self.parameters.get(name) for name in names}

    async def read_all_parameters(self):
        if not self.connected:
            raise RuntimeError("PX4 command transport is not connected")
        return dict(self.parameters)

    async def stored_mission_items(self):
        if not self.connected or not self.mission_readable:
            raise RuntimeError("mission download timed out")
        return self.mission_items

    async def write_parameter(self, name, value):
        self.writes.append((name, value))
        self.parameters[name] = value
        if self.keeps:
            self.saved[name] = value

    async def reboot_flight_controller(self):
        self.reboots += 1
        self.parameters = dict(self.saved)
        self._status_reads_until_back = 2


def _baseline(tmp_path: Path, controller, *, profile="opti_track", **kwargs):
    for name in ("opti_track.params", "real.params", "hil.params"):
        (tmp_path / name).write_text(BASELINE, encoding="utf-8")
    return Px4ParameterBaseline(
        profile=profile,
        adapter=controller,
        directory=tmp_path,
        ros_domain_id=kwargs.pop("ros_domain_id", 42),
        simulated_px4=kwargs.pop("simulated_px4", False),
        sleep=lambda _seconds: None,
        **kwargs,
    )


def test_a_matching_flight_controller_may_boot(tmp_path):
    baseline = _baseline(tmp_path, _FlightController(MATCHING))
    state = baseline.state()
    assert state["checked"] and state["matches"] and state["mismatches"] == []
    assert baseline.rejection_reason() is None


def test_a_differing_flight_controller_is_refused_and_names_the_command(tmp_path):
    controller = _FlightController({**MATCHING, "UXRCE_DDS_PRT": 8889, "EKF2_EV_DELAY": 0.0})
    reason = _baseline(tmp_path, controller).rejection_reason()
    assert reason == (
        "PX4 parameters differ from the opti_track baseline: UXRCE_DDS_PRT is 8889 "
        "(baseline 8888), EKF2_EV_DELAY is 0.0 (baseline 30.0). "
        "Run `iii px4 param-baseline --profile opti_track`."
    )


def test_an_unreadable_flight_controller_is_refused(tmp_path):
    reason = _baseline(tmp_path, _FlightController(MATCHING, connected=False)).rejection_reason()
    assert "could not be checked against the opti_track baseline" in reason
    assert "iii px4 param-baseline --profile opti_track" in reason


def test_the_dds_domain_is_held_to_the_provisioned_stack_domain(tmp_path):
    baseline = _baseline(tmp_path, _FlightController(MATCHING), ros_domain_id=7)
    assert baseline.state()["mismatches"] == [
        {"name": "UXRCE_DDS_DOM_ID", "expected": 7, "actual": 42}
    ]


@pytest.mark.parametrize(
    ("profile", "simulated"), [("hil", False), ("sim", False), ("opti_track", True)]
)
def test_profiles_that_fly_a_simulated_px4_are_not_checked(tmp_path, profile, simulated):
    controller = _FlightController({}, connected=False)
    baseline = _baseline(tmp_path, controller, profile=profile, simulated_px4=simulated)
    assert baseline.state()["applicable"] is False
    assert baseline.rejection_reason() is None
    with pytest.raises(RuntimeError):
        baseline.apply()


def test_apply_writes_only_the_differences_with_px4s_types_then_reboots_and_verifies(tmp_path):
    controller = _FlightController({**MATCHING, "UXRCE_DDS_PRT": 8889, "EKF2_EV_DELAY": 0.0})
    result = _baseline(tmp_path, controller).apply()
    # Each parameter is written with the type its baseline row declares.
    assert controller.writes == [("UXRCE_DDS_PRT", 8888), ("EKF2_EV_DELAY", 30.0)]
    assert isinstance(controller.writes[1][1], float)
    assert controller.reboots == 1
    assert result["rebooted"] and result["matches"]
    assert [item["name"] for item in result["changed"]] == ["UXRCE_DDS_PRT", "EKF2_EV_DELAY"]


def test_apply_leaves_a_matching_flight_controller_alone(tmp_path):
    controller = _FlightController(MATCHING)
    result = _baseline(tmp_path, controller).apply()
    assert result == {"profile": "opti_track", "changed": [], "rebooted": False, "matches": True}
    assert controller.writes == [] and controller.reboots == 0


def test_apply_fails_when_the_baseline_does_not_survive_the_reboot(tmp_path):
    controller = _FlightController({**MATCHING, "UXRCE_DDS_PRT": 8889}, keeps=False)
    ticks = iter(range(0, 100000, 5))
    baseline = _baseline(tmp_path, controller, clock=lambda: float(next(ticks)))
    with pytest.raises(RuntimeError, match="lost the baseline over its reboot"):
        baseline.apply()


def test_apply_reboots_through_the_daemons_reboot_and_verifies(tmp_path):
    controller = _FlightController({**MATCHING, "UXRCE_DDS_PRT": 8889})
    calls = []

    def rebooter():
        calls.append("reboot")
        controller.parameters = dict(controller.saved)
        return {"rebooted": True, "status": {"state": "done", "seconds": 11.0}}

    baseline = _baseline(tmp_path, controller, rebooter=rebooter)
    result = baseline.apply()
    assert calls == ["reboot"] and controller.reboots == 0
    assert result["rebooted"] is True and result["matches"] is True
    assert baseline.applying() is False


def test_apply_writes_and_leaves_the_reboot_to_the_operator_when_it_is_refused(tmp_path):
    controller = _FlightController({**MATCHING, "UXRCE_DDS_PRT": 8889})
    refusals = [{"code": "III_RUNNING", "reason": "III's flight stack is running", "resolve": "stop III",
                 "overridable": False}]
    seen = []
    baseline = _baseline(tmp_path, controller, rebooter=lambda: seen.append(baseline.applying()) or {
        "rebooted": False, "refused": True, "reason": refusals[0]["reason"], "refusals": refusals})
    result = baseline.apply()
    assert seen == [True]
    assert controller.writes == [("UXRCE_DDS_PRT", 8888)] and controller.reboots == 0
    assert result["rebooted"] is False and result["reboot_needed"] is True
    assert result["reboot_refused"] == "III's flight stack is running"
    assert result["reboot_refusals"] == refusals


def test_apply_fails_when_the_daemons_reboot_fails(tmp_path):
    controller = _FlightController({**MATCHING, "UXRCE_DDS_PRT": 8889})
    baseline = _baseline(tmp_path, controller, rebooter=lambda: {
        "rebooted": False, "refused": False, "reason": "PX4's heartbeat did not return within 120 s"})
    with pytest.raises(RuntimeError, match="written, but the flight controller reboot failed: PX4's heartbeat"):
        baseline.apply()


class _Daemon:
    def __init__(self):
        self.calls = []

    def boot(self, profile):
        self.calls.append("boot")
        return {"success": True}

    def start(self, **_kwargs):
        self.calls.append("start")
        return {"success": True}

    def stop(self, **_kwargs):
        self.calls.append("stop")
        return {"success": True}

    def shutdown(self, **_kwargs):
        self.calls.append("shutdown")
        return {"success": True}


def _handle(handlers, command_id) -> ActionStartResponse:
    return handlers.handle(
        CommandRequest(request_id="r", command_id=command_id, client_label="test", parameters={})
    )


def test_boot_and_start_are_refused_on_a_baseline_mismatch_but_stopping_is_not():
    daemon = _Daemon()
    handlers = RuntimeCommandHandlers(
        daemon_client=daemon,
        event_log=RuntimeEventLog(),
        px4_baseline_rejection=lambda: "PX4 parameters differ. Run `iii px4 param-baseline`.",
    )
    assert PX4_BASELINE_GATED_COMMANDS == {
        CommandId.RUNTIME_BOOT.value,
        CommandId.RUNTIME_SYSTEM_START.value,
        CommandId.RUNTIME_START.value,
    }
    for command_id in (CommandId.RUNTIME_BOOT.value, CommandId.RUNTIME_START.value):
        response = _handle(handlers, command_id)
        assert response.accepted is False
        assert "iii px4 param-baseline" in response.message
    assert daemon.calls == []
    assert _handle(handlers, CommandId.RUNTIME_STOP.value).accepted is True
    assert _handle(handlers, CommandId.RUNTIME_SHUTDOWN.value).accepted is True
    assert daemon.calls == ["stop", "shutdown"]


def test_boot_proceeds_when_the_baseline_matches():
    daemon = _Daemon()
    handlers = RuntimeCommandHandlers(
        daemon_client=daemon, event_log=RuntimeEventLog(), px4_baseline_rejection=lambda: None
    )
    assert _handle(handlers, CommandId.RUNTIME_BOOT.value).accepted is True
    assert daemon.calls == ["boot"]


def test_a_stored_mission_plan_is_refused_because_the_mission_switch_could_fly_it(tmp_path):
    state = _baseline(tmp_path, _FlightController(MATCHING, mission_items=7)).state()
    assert state["matches"] is True
    assert state["stored_mission_items"] == 7
    assert "holds a mission plan with 7 items" in state["rejection"]
    assert "QGroundControl" in state["rejection"]


def test_an_unreadable_mission_plan_is_refused(tmp_path):
    state = _baseline(tmp_path, _FlightController(MATCHING, mission_readable=False)).state()
    assert state["stored_mission_items"] is None
    assert "mission plan could not be read" in state["rejection"]


def test_no_mission_plan_and_matching_parameters_may_boot(tmp_path):
    state = _baseline(tmp_path, _FlightController(MATCHING)).state()
    assert state["stored_mission_items"] == 0
    assert state["rejection"] is None


def test_both_problems_are_named_together(tmp_path):
    differing = dict(MATCHING, UXRCE_DDS_PRT=8889)
    rejection = _baseline(tmp_path, _FlightController(differing, mission_items=2)).state()["rejection"]
    assert "differ from the opti_track baseline" in rejection and "2 items" in rejection


def test_a_read_returns_the_values_typed_as_px4_stores_them_and_writes_nothing(tmp_path):
    controller = _FlightController({**MATCHING, "MPC_THR_HOVER": 0.6200000047683716})
    baseline = _baseline(tmp_path, controller)
    reading = baseline.read(["MPC_THR_HOVER", "UXRCE_DDS_PRT", "NO_SUCH_PARAM"])
    assert reading["read"] is True and reading["complete"] is False
    assert reading["profile"] == "opti_track" and reading["applicable"] is True
    assert reading["parameters"] == [
        {"name": "MPC_THR_HOVER", "type": 9, "value": 0.6200000047683716},
        {"name": "UXRCE_DDS_PRT", "type": 6, "value": 8888},
    ]
    assert reading["missing"] == ["NO_SUCH_PARAM"]
    everything = baseline.read()
    assert everything["complete"] is True and len(everything["parameters"]) == 5
    assert controller.writes == [] and controller.reboots == 0


def test_a_read_through_a_link_that_is_down_says_so(tmp_path):
    reading = _baseline(tmp_path, _FlightController(MATCHING, connected=False)).read()
    assert reading["read"] is False and reading["parameters"] == []
    assert "the PX4 MAVLink link is not usable" in reading["detail"]


def test_a_simulated_px4_is_read_but_not_applicable(tmp_path):
    baseline = _baseline(tmp_path, _FlightController(MATCHING), profile="hil")
    reading = baseline.read(["UXRCE_DDS_PRT"])
    assert reading["read"] is True and reading["applicable"] is False


def test_the_read_endpoint(tmp_path):
    from fastapi.testclient import TestClient

    from iii_drone_runtime.api.app import RuntimeApiSettings, create_app

    controller = _FlightController({**MATCHING, "BAT1_CAPACITY": 7000.0})
    client = TestClient(create_app(
        settings=RuntimeApiSettings(runtime_id="t", runtime_name="T", profile="opti_track"),
        px4_parameter_baseline=_baseline(tmp_path, controller),
    ))
    named = client.get(
        "/cli/px4/parameters", params=[("name", "BAT1_CAPACITY"), ("name", "UXRCE_DDS_PRT"),
                                       ("name", "BAT1_CAPACITY")]
    ).json()
    assert named["read"] is True and named["missing"] == []
    # JSON keeps a whole float32 a float: 7000.0, not 7000.
    assert named["parameters"] == [
        {"name": "BAT1_CAPACITY", "type": 9, "value": 7000.0},
        {"name": "UXRCE_DDS_PRT", "type": 6, "value": 8888},
    ]
    assert isinstance(named["parameters"][0]["value"], float)
    everything = client.get("/cli/px4/parameters").json()
    assert everything["complete"] is True
    assert {item["name"] for item in everything["parameters"]} == set(controller.parameters)
    refused = client.get("/cli/px4/parameters", params={"name": "BAD NAME; rm"})
    assert refused.status_code == 400
    assert controller.writes == [] and controller.reboots == 0


def test_the_adapter_reads_every_parameter_with_its_type():
    from iii_drone_runtime.api.px4_adapter import PersistentPx4CommandAdapter

    class _Param:
        async def get_all_params(self):
            return SimpleNamespace(
                int_params=[SimpleNamespace(name="PWM_MAIN_MAX1", value=1980)],
                float_params=[SimpleNamespace(name="MPC_THR_HOVER", value=0.800000011920929)],
                custom_params=[],
            )

    adapter = PersistentPx4CommandAdapter(endpoint="127.0.0.1:50051", enabled=True)
    adapter._require_connected = lambda: SimpleNamespace(param=_Param())
    values = asyncio.run(adapter.read_all_parameters())
    assert values == {"PWM_MAIN_MAX1": 1980, "MPC_THR_HOVER": 0.800000011920929}
    assert isinstance(values["PWM_MAIN_MAX1"], int) and isinstance(values["MPC_THR_HOVER"], float)

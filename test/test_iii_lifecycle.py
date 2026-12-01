from iii_drone_runtime.api.app import RuntimeApiSettings
from iii_drone_runtime.api.iii_lifecycle import (
    REASON_DISARMED,
    REASON_MISSION_ENDED,
    REASON_OPERATION_ENDED,
    AutoStopMonitor,
    IiiLifecycle,
    LifecycleObservation,
    auto_stop_default,
    classify_iii,
)
from iii_drone_runtime.api.system_adapter import RuntimeSystemStatus


class _Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


class _Harness:
    """An auto stop whose stop runs inline and whose clock is stepped."""

    def __init__(self, *, enabled=True, stop_ok=True, grace=5.0):
        self.clock = _Clock()
        self.stops = []
        self.events = []
        self.stop_ok = stop_ok
        self.monitor = AutoStopMonitor(
            enabled=enabled,
            stop=self._stop,
            event=lambda message, severity, details: self.events.append((severity, message, details)),
            grace_seconds=grace,
            monotonic=self.clock,
            wall_clock=lambda: 1_764_590_000.0 + self.clock.now,
            spawn=lambda work: work(),
        )

    def _stop(self, reason):
        self.stops.append(reason)
        return (True, "stopped") if self.stop_ok else (False, "the daemon refused")

    def see(self, armed=False, mission=False, operation=False, iii="running", *, after=0.0):
        self.clock.now += after
        self.monitor.observe(LifecycleObservation(armed, mission, operation, iii))
        return self.monitor.state()

    def fly(self):
        """Armed in flight with III running, then disarmed."""
        self.see(armed=True)
        return self.see(armed=False, after=1.0)


# -- auto stop -------------------------------------------------------------------


def test_a_disarm_with_nothing_active_stops_iii_after_the_grace_period_and_a_recheck():
    harness = _Harness()
    state = harness.fly()
    assert state.state == "pending" and state.pending_reason == REASON_DISARMED
    assert state.stop_due_at is not None
    harness.see(after=4.0)
    assert harness.stops == []  # the grace period lets the recorder close the bag
    state = harness.see(after=1.5)
    assert harness.stops == [REASON_DISARMED]
    assert state.state == "idle"
    assert state.last_result == "stopped" and state.last_reason == REASON_DISARMED
    assert state.detail == "III stopped automatically after disarm (auto stop: disarmed)"
    severity, message, details = harness.events[-1]
    assert severity == "info" and message.startswith("III stopped automatically after disarm")
    assert details == {"reason": REASON_DISARMED, "result": "stopped"}
    # One stop per flight: nothing more while it stays disarmed.
    harness.see(iii="running", after=10.0)
    assert harness.stops == [REASON_DISARMED]


def test_arming_again_in_the_grace_period_cancels_the_stop():
    harness = _Harness()
    harness.fly()
    state = harness.see(armed=True, after=2.0)
    assert state.state == "idle" and state.last_result == "cancelled"
    assert "armed again" in state.last_detail
    harness.see(armed=True, after=10.0)
    assert harness.stops == []


def test_a_mission_active_at_the_disarm_stops_iii_only_once_it_ends():
    harness = _Harness()
    harness.see(armed=True, mission=True)
    state = harness.see(armed=False, mission=True, after=1.0)
    assert state.state == "idle" and "mission active" in state.detail
    harness.see(mission=True, after=60.0)
    assert harness.stops == []
    state = harness.see(mission=False, after=1.0)
    assert state.pending_reason == REASON_MISSION_ENDED
    harness.see(after=5.0)
    assert harness.stops == [REASON_MISSION_ENDED]


def test_a_mission_that_starts_in_the_grace_period_cancels_and_its_end_stops_iii():
    harness = _Harness()
    harness.fly()
    state = harness.see(mission=True, after=1.0)
    assert state.state == "idle" and state.last_result == "cancelled"
    harness.see(mission=True, after=10.0)
    harness.see(mission=False, after=1.0)
    harness.see(after=5.0)
    assert harness.stops == [REASON_MISSION_ENDED]


def test_a_custom_operation_counts_like_a_mission():
    harness = _Harness()
    harness.see(armed=True, operation=True)
    harness.see(armed=False, operation=True, after=1.0)
    harness.see(operation=True, after=30.0)
    assert harness.stops == []
    harness.see(operation=False, after=1.0)
    harness.see(after=5.0)
    assert harness.stops == [REASON_OPERATION_ENDED]


def test_nothing_is_stopped_while_armed():
    harness = _Harness()
    harness.see(armed=True)
    harness.see(armed=True, after=60.0)
    harness.see(armed=True, mission=True, after=1.0)
    harness.see(armed=True, mission=False, after=1.0)
    harness.see(armed=True, after=60.0)
    assert harness.stops == []
    assert harness.monitor.state().state == "idle"


def test_an_unreadable_mission_operation_or_arm_state_stops_nothing():
    for unreadable in ({"mission": None}, {"operation": None}, {"armed": None}):
        harness = _Harness()
        harness.see(armed=True)
        harness.see(armed=False, after=1.0)
        state = harness.see(**unreadable, after=1.0)
        assert state.state == "idle" and "cannot be read" in state.detail, unreadable
        assert state.last_result == "cancelled"
        harness.see(**unreadable, after=30.0)
        assert harness.stops == [], unreadable
        # Readable again and still disarmed with nothing active: the flight's
        # stop proceeds after a fresh grace period.
        harness.see(after=1.0)
        harness.see(after=5.0)
        assert harness.stops == [REASON_DISARMED], unreadable


def test_a_disarm_with_iii_not_running_or_starting_or_stopping_stops_nothing():
    for iii in ("stopped", "transition"):
        harness = _Harness()
        harness.see(armed=True, iii=iii)
        state = harness.see(armed=False, iii=iii, after=1.0)
        assert state.state == "idle" and "nothing to stop" in state.detail
        # The operator starts III later while still disarmed: not stopped.
        harness.see(iii="running", after=1.0)
        harness.see(iii="running", after=10.0)
        assert harness.stops == [], iii


def test_iii_stopped_by_the_operator_in_the_grace_period_cancels_the_stop():
    harness = _Harness()
    harness.fly()
    state = harness.see(iii="transition", after=1.0)
    assert state.last_result == "cancelled" and "starting or stopping" in state.last_detail
    harness.see(iii="stopped", after=10.0)
    assert harness.stops == []


def test_startup_states_trigger_nothing():
    harness = _Harness()
    # First look: disarmed with III running and no mission.
    harness.see(after=0.0)
    harness.see(after=10.0)
    # A mission ends without an observed disarm.
    harness.see(mission=True, after=1.0)
    harness.see(mission=False, after=1.0)
    harness.see(after=10.0)
    assert harness.stops == []


def test_a_disabled_monitor_never_stops():
    harness = _Harness(enabled=False)
    harness.fly()
    state = harness.see(after=10.0)
    assert harness.stops == []
    assert state.enabled is False and state.state == "disabled"


def test_a_failed_stop_is_reported_as_a_warning():
    harness = _Harness(stop_ok=False)
    harness.fly()
    state = harness.see(after=5.0)
    assert harness.stops == [REASON_DISARMED]
    assert state.last_result == "failed" and "the daemon refused" in state.last_detail
    assert harness.events[-1][0] == "warning"


def test_the_stop_is_announced_when_it_is_scheduled():
    harness = _Harness()
    harness.fly()
    severity, message, details = harness.events[-1]
    assert "III stops automatically in 5 s" in message
    assert details == {"reason": REASON_DISARMED, "result": "pending"}


def test_the_setting_defaults_to_the_aircraft_profiles_only():
    assert auto_stop_default("real") and auto_stop_default("opti_track")
    assert not auto_stop_default("sim") and not auto_stop_default("hil")
    assert not auto_stop_default(None)
    assert RuntimeApiSettings(profile="real").auto_stop_enabled is True
    assert RuntimeApiSettings(profile="hil").auto_stop_enabled is False
    assert RuntimeApiSettings(profile="sim", auto_stop_after_disarm=True).auto_stop_enabled is True
    assert RuntimeApiSettings(profile="real", auto_stop_after_disarm=False).auto_stop_enabled is False


def test_the_setting_reads_its_environment_variable(monkeypatch):
    monkeypatch.setenv("III_RUNTIME_API_PROFILE", "opti_track")
    monkeypatch.delenv("III_RUNTIME_AUTO_STOP_AFTER_DISARM", raising=False)
    assert RuntimeApiSettings.from_env().auto_stop_enabled is True
    monkeypatch.setenv("III_RUNTIME_AUTO_STOP_AFTER_DISARM", "0")
    assert RuntimeApiSettings.from_env().auto_stop_enabled is False
    monkeypatch.setenv("III_RUNTIME_API_PROFILE", "sim")
    monkeypatch.setenv("III_RUNTIME_AUTO_STOP_AFTER_DISARM", "1")
    assert RuntimeApiSettings.from_env().auto_stop_enabled is True


# -- III's state -----------------------------------------------------------------


def _process(desired):
    return {"alive": True, "desired_active": desired, "recovery_in_progress": False}


def test_iii_state_from_the_daemon_snapshot():
    running = {"booted": True, "active": True, "processes": {"a": _process(True)}, "services": {}}
    assert classify_iii(running, daemon_unit_active=True) == "running"
    assert classify_iii({"booted": False}, daemon_unit_active=True) == "stopped"
    stopped = {
        "booted": True,
        "active": False,
        "processes": {"a": _process(False)},
        "services": {"agent": {"alive": False, "ready": False}},
    }
    assert classify_iii(stopped, daemon_unit_active=True) == "stopped"
    starting = {**stopped, "processes": {"a": _process(True)}}
    assert classify_iii(starting, daemon_unit_active=True) == "transition"
    agent_up = {**stopped, "services": {"agent": {"alive": True, "ready": True}}}
    assert classify_iii(agent_up, daemon_unit_active=True) == "transition"
    assert classify_iii(None, daemon_unit_active=False) == "stopped"
    assert classify_iii(None, daemon_unit_active=True) == "unknown"


def _status(iii_state):
    return RuntimeSystemStatus("up", "active", "responding", True, True, iii_state=iii_state)


def test_the_lifecycle_cache_goes_stale_and_holds_transition_during_commands():
    clock = _Clock()
    lifecycle = IiiLifecycle(stale_seconds=5.0, monotonic=clock)
    assert lifecycle.state() == "unknown"
    assert lifecycle.observe(_status("stopped")) == "stopped"
    lifecycle.command_started()
    assert lifecycle.state() == "transition"
    lifecycle.command_finished()
    # What the daemon said before the command no longer holds.
    assert lifecycle.state() == "unknown"
    lifecycle.observe(_status("running"))
    assert lifecycle.state() == "running"
    clock.now += 6.0
    assert lifecycle.state() == "unknown"


def test_a_status_without_iii_state_is_classified_from_boot_and_activity():
    clock = _Clock()
    lifecycle = IiiLifecycle(monotonic=clock)
    assert lifecycle.observe(RuntimeSystemStatus("up", "active", "responding", False, None)) == "stopped"

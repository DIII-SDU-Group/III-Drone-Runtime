from iii_drone_runtime.api.iii_state import IiiLifecycle, classify_iii
from iii_drone_runtime.api.system_adapter import RuntimeSystemStatus


class _Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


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

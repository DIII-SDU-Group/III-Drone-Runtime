import asyncio
from datetime import datetime, timezone
from types import SimpleNamespace

import pytest

from iii_drone_runtime.api.clock_sync import ClockSyncState
from iii_drone_runtime.api.px4_adapter import PersistentPx4CommandAdapter
from iii_drone_runtime.api.px4_clock import (
    Px4ClockKeeper,
    date_command,
    decide,
    describe_offset,
    parse_date_output,
)

SETTLED = ClockSyncState(applicable=True, settled=True, detail="synchronized to 10.42.0.1")
UNSETTLED = ClockSyncState(applicable=True, settled=False, detail="chrony is not synchronized")
NOT_APPLICABLE = ClockSyncState(applicable=False, settled=True, detail="simulation host clock")
BEHIND = -(17 * 3600 + 20 * 60)  # what the lab flight controller showed on 2026-12-01


@pytest.mark.parametrize(
    "kwargs, set_clock, reason",
    [
        (dict(offset_seconds=None), False, "has not been received"),
        (dict(gps_fix="FIX_3D"), False, "follows GPS time"),
        (dict(gps_fix="RTK_FIXED"), False, "follows GPS time"),
        (dict(host_clock=UNSETTLED), False, "not a UTC source"),
        (dict(host_clock=NOT_APPLICABLE), False, "not a UTC source"),
        (dict(armed=True), False, "only set while disarmed"),
        (dict(armed=None), False, "only set while disarmed"),
        (dict(offset_seconds=-4.9), False, "within the threshold"),
        (dict(gps_fix="NO_FIX"), True, "no GPS time"),
        (dict(), True, "no GPS time"),
    ],
)
def test_the_clock_is_set_only_without_gps_from_a_synchronized_host_while_disarmed(
    kwargs, set_clock, reason
):
    values = dict(offset_seconds=BEHIND, gps_fix=None, host_clock=SETTLED, armed=False)
    values.update(kwargs)
    decision = decide(**values)
    assert decision.set_clock is set_clock
    assert reason in decision.reason


def test_the_date_command_is_explicit_utc_in_nuttx_format():
    assert date_command(datetime(2026, 12, 1, 10, 50, 13, tzinfo=timezone.utc)) == (
        'date -u -s "Dec 01 10:50:13 2026"'
    )


def test_offsets_read_naturally():
    assert describe_offset(BEHIND) == "17 h 20 min behind"
    assert describe_offset(2.5) == "2.5 s ahead"


class _Stream:
    def __init__(self, values):
        self.values = values

    def __aiter__(self):
        return self._generate()

    async def _generate(self):
        for value in self.values:
            yield value
            await asyncio.sleep(0)
        while True:
            await asyncio.sleep(3600)


class _Clock:
    def __init__(self, wall):
        self.wall = wall
        self.mono = 1000.0

    def advance(self, seconds):
        self.wall += seconds
        self.mono += seconds


class _Px4:
    """A PX4 shell: date -u prints its clock, date -u -s sets it."""

    def __init__(self, clock, offset, gps_fix="NO_GPS", fail=False):
        self.clock = clock
        self.offset = offset
        self.sent = []
        self.fail = fail
        self.output = asyncio.Queue()
        self.telemetry = SimpleNamespace(
            gps_info=lambda: _Stream([SimpleNamespace(fix_type=SimpleNamespace(name=gps_fix))])
        )
        self.shell = SimpleNamespace(send=self._send, receive=self._receive)

    async def _send(self, command):
        if self.fail:
            raise RuntimeError("shell unavailable")
        self.sent.append(command)
        await self.output.put(f"nsh> {command}\n")
        if command.startswith("date -u -s"):
            stamp = datetime.strptime(command.split('"')[1], "%b %d %H:%M:%S %Y")
            self.offset = stamp.replace(tzinfo=timezone.utc).timestamp() - self.clock.wall
        elif command == "date -u":
            now = datetime.fromtimestamp(self.clock.wall + self.offset, timezone.utc)
            await self.output.put(now.strftime("%a, %b %d %H:%M:%S %Y") + "\nnsh> ")

    async def _receive(self):
        while True:
            yield await self.output.get()


def _keeper(clock, events, host=SETTLED):
    return Px4ClockKeeper(
        enabled=True,
        host_clock=lambda: host,
        event=events.append,
        check_interval_seconds=0.01,
        wall_clock=lambda: clock.wall,
        monotonic=lambda: clock.mono,
    )


async def _run_for(keeper, px4, armed, seconds=1.6):
    task = asyncio.create_task(keeper.run(px4, lambda: armed))
    await asyncio.sleep(seconds)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task


def test_date_output_is_read_as_utc():
    text = 'nsh> date -u\nTue, Dec 01 10:59:30 2026\nnsh> '
    assert parse_date_output(text) == datetime(2026, 12, 1, 10, 59, 30, tzinfo=timezone.utc)
    assert parse_date_output("nsh> ") is None


def test_the_keeper_reads_a_lagging_clock_sets_it_once_and_reports_it():
    clock = _Clock(1796121012.95)
    events = []
    px4 = _Px4(clock, BEHIND)
    keeper = _keeper(clock, events)
    asyncio.run(_run_for(keeper, px4, armed=False))
    sets = [c for c in px4.sent if c.startswith("date -u -s")]
    assert sets == ['date -u -s "Dec 01 10:30:13 2026"']  # once: retries wait a minute
    assert "17 h 20 min behind" in events[0] and "no GPS time" in events[0]
    state = keeper.state()
    assert state.last_set_offset_seconds == pytest.approx(BEHIND, abs=1.0)
    assert state.last_set_at == "2026-12-01T10:30:13+00:00"
    assert abs(state.offset_seconds) <= 1.0  # read back after setting
    assert state.source == "onboard computer"


def test_the_keeper_leaves_a_gps_clock_alone():
    clock = _Clock(1796121012.95)
    events = []
    px4 = _Px4(clock, BEHIND, gps_fix="FIX_3D")
    keeper = _keeper(clock, events)
    asyncio.run(_run_for(keeper, px4, armed=False, seconds=0.3))
    assert not [c for c in px4.sent if "-s" in c] and events == []
    assert keeper.state().source == "gps"


def test_the_keeper_waits_while_armed_and_for_a_synchronized_host():
    clock = _Clock(1796121012.95)
    armed_px4 = _Px4(clock, BEHIND)
    asyncio.run(_run_for(_keeper(clock, []), armed_px4, armed=True, seconds=0.3))
    unsettled_px4 = _Px4(clock, BEHIND)
    asyncio.run(_run_for(_keeper(clock, [], host=UNSETTLED), unsettled_px4, armed=False, seconds=0.3))
    assert not [c for c in armed_px4.sent + unsettled_px4.sent if "-s" in c]
    assert "date -u" in armed_px4.sent  # it still watches the clock


def test_a_clock_within_the_threshold_is_left_alone():
    clock = _Clock(1796121012.95)
    px4 = _Px4(clock, -3.0)
    keeper = _keeper(clock, [])
    asyncio.run(_run_for(keeper, px4, armed=False, seconds=0.3))
    assert not [c for c in px4.sent if "-s" in c]
    assert keeper.state().source == "in sync"


def test_a_stale_reading_is_not_used():
    clock = _Clock(1796121012.0)
    keeper = _keeper(clock, [])
    keeper.record_offset(BEHIND)
    assert keeper.offset_seconds() == pytest.approx(BEHIND)
    clock.advance(61.0)
    assert keeper.offset_seconds() is None


def test_a_failed_shell_does_not_end_the_keeper():
    clock = _Clock(1796121012.95)
    keeper = _keeper(clock, [])
    asyncio.run(_run_for(keeper, _Px4(clock, BEHIND, fail=True), armed=False, seconds=0.3))
    assert "shell unavailable" in keeper.state().last_error


def test_a_disabled_keeper_reports_that_it_does_not_manage_the_clock():
    keeper = Px4ClockKeeper(enabled=False, host_clock=lambda: SETTLED)
    state = keeper.state()
    assert state.enabled is False and state.source == "not managed"


def test_the_adapter_status_carries_the_clock_state():
    keeper = Px4ClockKeeper(enabled=True, host_clock=lambda: SETTLED)
    adapter = PersistentPx4CommandAdapter(enabled=False, clock_keeper=keeper)
    clock_state = adapter.status().as_dict()["px4_clock"]
    assert clock_state["enabled"] is True
    assert clock_state["source"] == "unsynchronized"
    assert PersistentPx4CommandAdapter(enabled=False).status().as_dict()["px4_clock"] is None

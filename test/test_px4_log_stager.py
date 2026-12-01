import asyncio
from dataclasses import dataclass
from datetime import datetime, timezone
from types import SimpleNamespace

import pytest

from iii_drone_runtime.api.px4_adapter import PersistentPx4CommandAdapter
from iii_drone_runtime.api.px4_log_stager import (
    Px4LogEntry,
    Px4LogStager,
    RosbagEvidenceIndex,
    sort_log,
)

FLIGHT = SimpleNamespace(id=7, date="2026-12-01T14:15:02Z", size_bytes=4000)
FLIGHT_PATH = "2026-12-01/2026-12-01_14-15-02Z.ulg"
EARLIER = SimpleNamespace(id=6, date="2026-12-01T10:00:00Z", size_bytes=3000)
EARLIER_PATH = "2026-12-01/2026-12-01_10-00-00Z.ulg"
OLDEST = SimpleNamespace(id=5, date="2026-11-30T09:00:00Z", size_bytes=2000)
OLDEST_PATH = "2026-11-30/2026-11-30_09-00-00Z.ulg"

# This runtime first connected before every log above (they are its own) or after.
BEFORE_LOGS = datetime(2026, 11, 1, tzinfo=timezone.utc).timestamp()
AFTER_LOGS = datetime(2026, 12, 2, tzinfo=timezone.utc).timestamp()


class _LogFiles:
    """MAVSDK's log_files plugin.

    Like mavsdk_server, a download runs on its own: closing the progress
    stream does not stop it, it writes on until the log is complete.
    """

    def __init__(self, entries, *, steps=4, step_seconds=0.005, short_by=0, grow=None):
        self.entries = list(entries)
        self.steps = steps
        self.step_seconds = step_seconds
        self.short_by = short_by
        # An entry id whose size grows at every listing (a log still open).
        self.grow = grow
        self.downloads = []
        self.listings = 0
        self.exclusive = None
        self.held_exclusive = []
        self.active = 0
        self.max_active = 0
        self.servers = []

    async def get_entries(self):
        self.listings += 1
        if self.grow is not None:
            self.entries = [
                SimpleNamespace(id=e.id, date=e.date, size_bytes=e.size_bytes + 100)
                if e.id == self.grow
                else e
                for e in self.entries
            ]
        return list(self.entries)

    async def download_log_file(self, entry, path):
        self.downloads.append((entry.id, path))
        if self.exclusive is not None:
            self.held_exclusive.append(self.exclusive.locked())
        size = entry.size_bytes - self.short_by
        written = [0]
        done = asyncio.Event()

        async def server():
            self.active += 1
            self.max_active = max(self.max_active, self.active)
            chunk = max(1, size // self.steps)
            try:
                with open(path, "wb") as handle:
                    while written[0] < size:
                        count = min(chunk, size - written[0])
                        handle.write(b"x" * count)
                        handle.flush()
                        written[0] += count
                        await asyncio.sleep(self.step_seconds)
            finally:
                self.active -= 1
                done.set()

        self.servers.append(asyncio.create_task(server()))
        while not done.is_set():
            yield SimpleNamespace(progress=written[0] / max(1, size))
            await asyncio.sleep(self.step_seconds)


class _Vehicle:
    def __init__(self, armed):
        self.armed = armed

    def __call__(self):
        return self.armed


class _Iii:
    """III's state as the runtime's lifecycle observer reports it."""

    def __init__(self, state="stopped"):
        self.state = state

    def __call__(self):
        return self.state


def _stager(tmp_path, events=None, *, profile="real", wall=BEFORE_LOGS, settle=0.03, iii=None):
    return Px4LogStager(
        root=tmp_path,
        profile=profile,
        event=(lambda message, severity: events.append((severity, message))) if events is not None else None,
        iii_state=iii,
        settle_seconds=settle,
        stable_seconds=0.02,
        poll_seconds=0.005,
        drain_quiet_seconds=0.05,
        drain_stall_seconds=0.5,
        wall_clock=lambda: wall,
    )


async def _wait_for(predicate, timeout=3.0):
    deadline = asyncio.get_running_loop().time() + timeout
    while asyncio.get_running_loop().time() < deadline:
        if predicate():
            return
        await asyncio.sleep(0.005)
    raise AssertionError("condition was not reached before timeout")


async def _stop(task):
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task


def _files(root):
    return sorted(path.relative_to(root).as_posix() for path in root.rglob("*") if path.is_file())


def _ids(log_files):
    return [entry_id for entry_id, _ in log_files.downloads]


def _recording(root, profile, stamp, segment="manual"):
    path = root / profile / "rosbags" / stamp[:10] / segment / stamp
    path.mkdir(parents=True)
    (path / "metadata.yaml").write_text("m")
    return path


def test_entries_are_named_like_iii_px4_log_pull():
    dated = Px4LogEntry(7, "2026-12-01T14:15:02Z", 4000)
    assert dated.relative_path.as_posix() == FLIGHT_PATH
    undated = Px4LogEntry(3, "1970-01-01T00:00:00Z", 1234)
    assert undated.when is None
    assert undated.relative_path.as_posix() == "undated/log_id3_1234.ulg"
    assert Px4LogEntry(4, "garbage", 5).relative_path.as_posix() == "undated/log_id4_5.ulg"


def test_a_disarm_stages_the_newest_log_once_under_the_runtimes_profile(tmp_path):
    events = []
    stager = _stager(tmp_path, events)
    staged = tmp_path / "real" / "px4-logs" / EARLIER_PATH
    staged.parent.mkdir(parents=True)
    staged.write_bytes(b"x" * 3000)
    log_files = _LogFiles([EARLIER, FLIGHT])
    vehicle = _Vehicle(True)

    async def scenario():
        exclusive = asyncio.Lock()
        log_files.exclusive = exclusive
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=log_files), vehicle, exclusive))
        await asyncio.sleep(0.08)
        assert log_files.listings == 0  # nothing while armed
        vehicle.armed = False
        await _wait_for(lambda: stager.state().last_staged_file is not None)
        await asyncio.sleep(0.1)
        await _stop(task)

    asyncio.run(scenario())
    assert _ids(log_files) == [7]
    assert log_files.downloads[0][1].endswith(FLIGHT_PATH + ".part")
    assert log_files.held_exclusive == [True]  # the clock keeper waits meanwhile
    assert _files(tmp_path) == [f"real/px4-logs/{EARLIER_PATH}", f"real/px4-logs/{FLIGHT_PATH}"]
    state = stager.state()
    assert state.last_staged_file == str(tmp_path / "real" / "px4-logs" / FLIGHT_PATH)
    assert state.last_staged_size_bytes == 4000
    assert state.staged_count == 1 and state.pending_count == 0
    assert state.last_error is None
    assert "profile real: recorded in this runtime session" in events[-1][1]


def test_back_sync_stages_every_missing_log_newest_first_and_skips_any_profiles_copy(tmp_path):
    # EARLIER is staged under another profile already: never twice.
    elsewhere = tmp_path / "opti_track" / "px4-logs" / EARLIER_PATH
    elsewhere.parent.mkdir(parents=True)
    elsewhere.write_bytes(b"x" * 3000)
    stager = _stager(tmp_path)
    log_files = _LogFiles([OLDEST, EARLIER, FLIGHT])
    exclusive = asyncio.Lock()
    log_files.exclusive = exclusive

    async def scenario():
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=log_files), _Vehicle(False), exclusive))
        await _wait_for(lambda: stager.state().staged_count == 2)
        await asyncio.sleep(0.05)
        await _stop(task)

    asyncio.run(scenario())
    assert _ids(log_files) == [7, 5]
    # The lock is taken per log, so the clock keeper runs between logs.
    assert log_files.held_exclusive == [True, True]
    assert _files(tmp_path) == [
        f"opti_track/px4-logs/{EARLIER_PATH}",
        f"real/px4-logs/{OLDEST_PATH}",
        f"real/px4-logs/{FLIGHT_PATH}",
    ]
    assert stager.state().pending_count == 0


def test_no_download_starts_soon_after_connecting(tmp_path):
    stager = _stager(tmp_path, settle=0.4)
    log_files = _LogFiles([FLIGHT])

    async def scenario():
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=log_files), _Vehicle(False)))
        await asyncio.sleep(0.2)
        assert log_files.listings == 0
        await _wait_for(lambda: stager.state().staged_count == 1)
        await _stop(task)

    asyncio.run(scenario())


def test_arming_cancels_lets_the_transfer_drain_and_disarm_resumes_newest_first(tmp_path):
    events = []
    stager = _stager(tmp_path, events)
    log_files = _LogFiles([EARLIER, FLIGHT], steps=100, step_seconds=0.005)
    vehicle = _Vehicle(False)
    logs = tmp_path / "real" / "px4-logs"

    async def scenario():
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=log_files), vehicle))
        await _wait_for(lambda: (stager.state().progress or 0) > 0.05)
        assert stager.state().state == "downloading"
        assert stager.state().current_file == FLIGHT_PATH
        assert stager.state().current_profile == "real"
        vehicle.armed = True
        await _wait_for(lambda: stager.state().state == "waiting_for_disarm")
        # The partial file is moved aside at once: no .ulg, no .part.
        assert not (logs / FLIGHT_PATH).exists()
        assert not (logs / (FLIGHT_PATH + ".part")).exists()
        assert "armed during the download" in stager.state().detail
        # MAVSDK still fetches it; once PX4 stops sending, it is deleted.
        await _wait_for(lambda: log_files.active == 0)
        await _wait_for(lambda: _files(tmp_path) == [])
        assert _ids(log_files) == [7]  # the backlog is paused while armed
        # The next flight's log appears; after the disarm it comes first.
        log_files.steps, log_files.step_seconds = 4, 0.005
        log_files.entries.append(SimpleNamespace(id=8, date="2026-12-01T15:00:00Z", size_bytes=2000))
        vehicle.armed = False
        await _wait_for(lambda: stager.state().staged_count == 3)
        await _stop(task)

    asyncio.run(scenario())
    assert _ids(log_files) == [7, 8, 7, 6]
    assert log_files.max_active == 1  # never two transfers in one mavsdk_server
    assert _files(tmp_path) == [
        f"real/px4-logs/{EARLIER_PATH}",
        f"real/px4-logs/{FLIGHT_PATH}",
        "real/px4-logs/2026-12-01/2026-12-01_15-00-00Z.ulg",
    ]


def test_a_new_download_waits_for_a_cancelled_one_to_finish(tmp_path):
    # A quick arm and disarm (PX4's preflight auto-disarm): the cancelled
    # transfer is still running when the stager may start again.
    stager = _stager(tmp_path)
    log_files = _LogFiles([EARLIER, FLIGHT], steps=60, step_seconds=0.01)
    vehicle = _Vehicle(False)

    async def scenario():
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=log_files), vehicle))
        await _wait_for(lambda: (stager.state().progress or 0) > 0.05)
        vehicle.armed = True
        await _wait_for(lambda: stager.state().state == "waiting_for_disarm")
        vehicle.armed = False
        await _wait_for(lambda: stager.state().state == "draining")
        assert log_files.active == 1 and len(log_files.downloads) == 1
        await _wait_for(lambda: stager.state().staged_count == 2)
        await _stop(task)

    asyncio.run(scenario())
    assert _ids(log_files) == [7, 7, 6]
    assert log_files.max_active == 1


# -- the gate: disarmed and III stopped ------------------------------------------


def test_nothing_is_staged_while_iii_runs_and_iii_stopping_starts_the_pass(tmp_path):
    iii = _Iii("running")
    stager = _stager(tmp_path, iii=iii)
    log_files = _LogFiles([FLIGHT])

    async def scenario():
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=log_files), _Vehicle(False)))
        await _wait_for(lambda: stager.state().state == "waiting_for_iii_stop")
        assert "waiting for III to stop" in stager.state().detail
        await asyncio.sleep(0.1)
        assert log_files.listings == 0
        iii.state = "transition"  # stopping is not stopped
        await asyncio.sleep(0.05)
        assert log_files.listings == 0
        iii.state = "stopped"
        await _wait_for(lambda: stager.state().staged_count == 1)
        await _stop(task)

    asyncio.run(scenario())
    assert _files(tmp_path) == [f"real/px4-logs/{FLIGHT_PATH}"]


def test_a_disarm_while_iii_is_stopped_starts_the_pass(tmp_path):
    stager = _stager(tmp_path, iii=_Iii("stopped"))
    log_files = _LogFiles([FLIGHT])
    vehicle = _Vehicle(True)

    async def scenario():
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=log_files), vehicle))
        await _wait_for(lambda: stager.state().state == "waiting_for_disarm")
        await asyncio.sleep(0.05)
        assert log_files.listings == 0
        vehicle.armed = False
        await _wait_for(lambda: stager.state().staged_count == 1)
        await _stop(task)

    asyncio.run(scenario())


def test_an_unknown_iii_state_or_arm_state_stages_nothing(tmp_path):
    iii = _Iii("unknown")
    stager = _stager(tmp_path, iii=iii)
    log_files = _LogFiles([FLIGHT])
    vehicle = _Vehicle(None)

    async def scenario():
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=log_files), vehicle))
        await _wait_for(lambda: stager.state().detail == "waiting for PX4's arm state")
        vehicle.armed = False
        await _wait_for(lambda: "III's state is unknown" in stager.state().detail)
        await asyncio.sleep(0.05)
        assert log_files.listings == 0
        await _stop(task)

    asyncio.run(scenario())


def test_iii_starting_cancels_the_download_lets_it_drain_and_the_next_stop_resumes(tmp_path):
    events = []
    iii = _Iii("stopped")
    stager = _stager(tmp_path, events, iii=iii)
    log_files = _LogFiles([EARLIER, FLIGHT], steps=100, step_seconds=0.005)

    async def scenario():
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=log_files), _Vehicle(False)))
        await _wait_for(lambda: (stager.state().progress or 0) > 0.05)
        # The start is reported, never held up.
        note = stager.iii_start_requested()
        assert note is not None and FLIGHT_PATH in note and "cancelled" in note
        iii.state = "transition"
        await _wait_for(lambda: stager.state().state == "waiting_for_iii_stop")
        assert "III started during the download" in stager.state().detail
        # MAVSDK still fetches it; once PX4 stops sending, it is deleted.
        await _wait_for(lambda: log_files.active == 0)
        await _wait_for(lambda: _files(tmp_path) == [])
        iii.state = "running"
        await asyncio.sleep(0.05)
        assert _ids(log_files) == [7]
        log_files.steps = 4
        iii.state = "stopped"
        await _wait_for(lambda: stager.state().staged_count == 2)
        await _stop(task)

    asyncio.run(scenario())
    assert _ids(log_files) == [7, 7, 6]
    assert log_files.max_active == 1
    messages = [message for _, message in events]
    assert any(message.startswith("III start requested during the download") for message in messages)
    assert any(message.startswith("III started during the download") for message in messages)


def test_a_iii_start_while_idle_has_nothing_to_report(tmp_path):
    assert _stager(tmp_path).iii_start_requested() is None


def test_partial_files_left_from_a_previous_connection_are_removed(tmp_path):
    logs = tmp_path / "real" / "px4-logs" / "2026-12-01"
    logs.mkdir(parents=True)
    (logs / "2026-12-01_14-15-02Z.ulg.part").write_bytes(b"x")
    (logs / "2026-12-01_14-15-02Z.ulg.part.cancelled").write_bytes(b"x")
    stager = _stager(tmp_path, settle=10.0)

    async def scenario():
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=_LogFiles([])), _Vehicle(True)))
        await asyncio.sleep(0.02)
        await _stop(task)

    asyncio.run(scenario())
    assert _files(tmp_path) == []


def test_a_log_still_being_written_is_not_taken(tmp_path):
    # PX4's log from boot stays open until the first disarm.
    stager = _stager(tmp_path)
    log_files = _LogFiles([EARLIER, FLIGHT], grow=FLIGHT.id)

    async def scenario():
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=log_files), _Vehicle(False)))
        await _wait_for(lambda: stager.state().last_staged_file is not None)
        await asyncio.sleep(0.05)
        await _stop(task)

    asyncio.run(scenario())
    assert _ids(log_files) == [6]
    assert _files(tmp_path) == [f"real/px4-logs/{EARLIER_PATH}"]


def test_a_short_download_is_an_error_and_leaves_no_file(tmp_path):
    events = []
    stager = _stager(tmp_path, events)
    log_files = _LogFiles([FLIGHT], short_by=10)

    async def scenario():
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=log_files), _Vehicle(False)))
        await _wait_for(lambda: stager.state().last_error is not None)
        await asyncio.sleep(0.02)
        assert not task.done()  # it keeps going
        await _stop(task)

    asyncio.run(scenario())
    assert "PX4 lists 4000" in stager.state().last_error
    assert _files(tmp_path) == []
    assert events[-1][0] == "warning"


def test_a_failing_listing_is_recorded_and_the_stager_keeps_going(tmp_path):
    stager = _stager(tmp_path)

    class _Broken:
        async def get_entries(self):
            raise RuntimeError("LOG_REQUEST_LIST timed out")

    async def scenario():
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=_Broken()), _Vehicle(False)))
        await _wait_for(lambda: stager.state().last_error is not None)
        assert not task.done()
        await _stop(task)

    asyncio.run(scenario())
    assert "LOG_REQUEST_LIST timed out" in stager.state().last_error
    assert stager.state().state == "idle"


def test_a_profile_without_flight_data_does_not_stage(tmp_path):
    state = Px4LogStager(root=tmp_path, profile=None).state()
    assert state.enabled is False and state.state == "disabled"


# -- sorting by evidence --------------------------------------------------------


def _sort(tmp_path, entry, *, next_start=None, session_start=None):
    index = RosbagEvidenceIndex(tmp_path)
    return sort_log(
        Px4LogEntry(entry.id, entry.date, entry.size_bytes),
        next_start=next_start,
        own_profile="real",
        session_start=session_start,
        evidence=lambda: index,
    )


def test_a_log_recorded_in_this_runtime_session_is_the_runtimes_profile(tmp_path):
    _recording(tmp_path, "sim", "2026-12-01_14-16-00Z")
    session = datetime(2026, 12, 1, 14, 0, tzinfo=timezone.utc)
    assert _sort(tmp_path, FLIGHT, session_start=session) == ("real", "recorded in this runtime session")


def test_an_older_log_follows_the_recordings_made_during_it(tmp_path):
    _recording(tmp_path, "opti_track", "2026-12-01_14-16-00Z")
    _recording(tmp_path, "opti_track", "2026-12-01_14-18-30Z", segment="custom-operation")
    # A recording after the next log started is not evidence for this one.
    _recording(tmp_path, "sim", "2026-12-01_15-30-00Z")
    next_start = datetime(2026, 12, 1, 15, 0, tzinfo=timezone.utc)
    assert _sort(tmp_path, FLIGHT, next_start=next_start) == (
        "opti_track",
        "rosbag evidence opti_track/2026-12-01/manual/2026-12-01_14-16-00Z",
    )


def test_no_or_conflicting_evidence_and_undated_logs_are_unknown(tmp_path):
    assert _sort(tmp_path, FLIGHT) == ("unknown", "no rosbag evidence")
    _recording(tmp_path, "opti_track", "2026-12-01_14-16-00Z")
    _recording(tmp_path, "real", "2026-12-01_14-20-00Z")
    assert _sort(tmp_path, FLIGHT) == ("unknown", "conflicting rosbag evidence: opti_track, real")
    undated = SimpleNamespace(id=3, date="1970-01-01T00:00:00Z", size_bytes=1234)
    assert _sort(tmp_path, undated) == ("unknown", "undated (PX4 had no clock)")


def test_the_evidence_index_reads_names_and_falls_back_to_segment_yaml(tmp_path):
    _recording(tmp_path, "hil", "2026-12-01_14-16-00Z")
    odd = tmp_path / "hil" / "rosbags" / "2026-12-01" / "manual" / "renamed"
    odd.mkdir(parents=True)
    (odd / "segment.yaml").write_text("started_at: '2026-12-01T14:17:00Z'\nprofile: hil\n")
    (tmp_path / "unknown" / "rosbags" / "2026-12-01" / "manual" / "2026-12-01_14-16-30Z").mkdir(parents=True)
    index = RosbagEvidenceIndex(tmp_path)
    start = datetime(2026, 12, 1, 14, 0, tzinfo=timezone.utc)
    assert [row.recording_id for row in index.within(start, None)] == [
        "hil/2026-12-01/manual/2026-12-01_14-16-00Z",
        "hil/2026-12-01/manual/renamed",
    ]


def test_back_sync_sorts_each_log_into_its_profile_and_reports_why(tmp_path):
    events = []
    # This runtime (real) connected after all three logs were recorded.
    stager = _stager(tmp_path, events, wall=AFTER_LOGS)
    _recording(tmp_path, "opti_track", "2026-12-01_14-16-00Z")  # during FLIGHT
    _recording(tmp_path, "sim", "2026-12-01_10-05-00Z")  # during EARLIER
    undated = SimpleNamespace(id=2, date="1970-01-01T00:00:00Z", size_bytes=1234)
    log_files = _LogFiles([undated, OLDEST, EARLIER, FLIGHT])

    async def scenario():
        task = asyncio.create_task(stager.run(SimpleNamespace(log_files=log_files), _Vehicle(False)))
        await _wait_for(lambda: stager.state().staged_count == 4)
        await _stop(task)

    asyncio.run(scenario())
    assert _ids(log_files) == [7, 6, 5, 2]
    assert [path for path in _files(tmp_path) if "px4-logs" in path] == [
        f"opti_track/px4-logs/{FLIGHT_PATH}",
        f"sim/px4-logs/{EARLIER_PATH}",
        f"unknown/px4-logs/{OLDEST_PATH}",
        "unknown/px4-logs/undated/log_id2_1234.ulg",
    ]
    reasons = [message.split("; ", 1)[1] for _, message in events if message.startswith("PX4 log staged")]
    assert reasons == [
        "profile opti_track: rosbag evidence opti_track/2026-12-01/manual/2026-12-01_14-16-00Z",
        "profile sim: rosbag evidence sim/2026-12-01/manual/2026-12-01_10-05-00Z",
        "profile unknown: no rosbag evidence",
        "profile unknown: undated (PX4 had no clock)",
    ]


# -- on the PX4 adapter's connection ----------------------------------------


@dataclass
class _ConnectionState:
    is_connected: bool


class _System:
    def __init__(self, log_files):
        self.armed = True
        self.log_files = log_files
        self.core = SimpleNamespace(connection_state=self._connection_state)
        self.telemetry = SimpleNamespace(
            armed=lambda: self._changes(lambda: self.armed),
            flight_mode=lambda: self._changes(lambda: "POSITION"),
            in_air=lambda: self._changes(lambda: False),
        )

    async def _connection_state(self):
        yield _ConnectionState(True)
        await asyncio.Event().wait()

    async def _changes(self, value):
        previous = object()
        while True:
            if value() != previous:
                previous = value()
                yield previous
            await asyncio.sleep(0.005)


class _Keeper:
    def __init__(self):
        self.exclusive = None

    async def run(self, system, armed, exclusive=None):
        self.exclusive = exclusive
        await asyncio.Event().wait()

    def state(self):
        return SimpleNamespace(as_dict=lambda: {})


def test_the_adapter_stages_after_a_disarm_and_shares_the_lock_with_the_clock_keeper(tmp_path):
    log_files = _LogFiles([FLIGHT])
    system = _System(log_files)
    keeper = _Keeper()
    stager = _stager(tmp_path)

    async def scenario():
        adapter = PersistentPx4CommandAdapter(
            endpoint="udp://test",
            system_factory=lambda endpoint: system,
            reconnect_backoff_seconds=0.01,
            clock_keeper=keeper,
            log_stager=stager,
        )
        await adapter.start()
        await _wait_for(lambda: adapter.status().armed is True)
        await asyncio.sleep(0.05)
        assert log_files.listings == 0
        log_files.exclusive = keeper.exclusive
        system.armed = False
        await _wait_for(lambda: stager.state().last_staged_file is not None)
        await adapter.stop()

    asyncio.run(scenario())
    assert keeper.exclusive is not None
    assert log_files.held_exclusive == [True]
    assert _files(tmp_path) == [f"real/px4-logs/{FLIGHT_PATH}"]

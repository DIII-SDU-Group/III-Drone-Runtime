import os
from datetime import datetime, timedelta, timezone
from types import SimpleNamespace

from fastapi.testclient import TestClient

from iii_drone_contracts import CommandId
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.mission_status import MissionStatusCache


ACTIVE_ID = "2026-12-01/manual/2026-12-01_14-15-02Z"
FINISHED_ID = "2026-12-01/inspection-production/2026-12-01_14-02-10Z"


class _FakeRosbagAdapter:
    """The flight recorder's status service and its recordings."""

    def __init__(self):
        self.state = {
            "recording": False,
            "segment": "",
            "recording_id": "",
            "output_dir": "",
            "artifact_root": "/home/iii/ws/flight-data/sim/rosbags",
            "pid": 0,
            "started_at": "",
            "start_reason": "",
            "flight_id": "",
            "airborne": False,
            "mission_active": False,
            "mission_id": "",
            "custom_operation_active": False,
            "topics": [],
            "size_bytes": 0,
            "free_space_bytes": 10 << 30,
            "error": "",
            "message": "",
        }
        self.recordings = [
            {
                "recording_id": FINISHED_ID,
                "date": "2026-12-01",
                "segment": "inspection-production",
                "path": f"/home/iii/ws/flight-data/sim/rosbags/{FINISHED_ID}",
                "state": "finished",
                "size_bytes": 123,
            }
        ]

    def status(self):
        return dict(self.state)

    def list_recordings(self):
        return [dict(row) for row in self.recordings]

    def record(self, **fields):
        self.state.update(
            recording=True,
            segment="manual",
            recording_id=ACTIVE_ID,
            output_dir=f"/home/iii/ws/flight-data/sim/rosbags/{ACTIVE_ID}",
            pid=4242,
            started_at="2026-12-01T14:15:02Z",
            start_reason="takeoff",
            flight_id="2026-12-01_14-15-02Z",
            airborne=True,
            topics=["/fmu/out/vehicle_odometry", "/tf", "/rosout"],
            size_bytes=2048,
        )
        self.state.update(fields)
        self.recordings.insert(
            0,
            {
                "recording_id": ACTIVE_ID,
                "date": "2026-12-01",
                "segment": "manual",
                "path": self.state["output_dir"],
                "state": "incomplete",
                "size_bytes": 2048,
            },
        )


def _mission_cache(*, active=False):
    cache = MissionStatusCache()
    cache.handle_message(
        SimpleNamespace(
            active_catalog_id="inspection-production",
            catalog_hash="sha256:" + "a" * 64,
            active_entry_hash="sha256:" + "b" * 64,
            default_catalog_id="inspection-production",
            configuration_profile="sim",
            classification="production",
            compatible_profiles=["real", "opti_track", "sim"],
            temporary_override=False,
            experimental=False,
            experimental_warning="",
            catalog_ready=True,
            catalog_error="",
            mission_active=active,
            mission_state_label="active" if active else "ready",
            required_modes=["mission"],
            registered_modes=["mission"],
            owned_mode="Mission",
            control_owner="mission" if active else "",
            ready=True,
            degraded=False,
            degraded_reasons=[],
            required_modes_registered=True,
        )
    )
    return cache


def _client(adapter, *, mission_active=False):
    return TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="test-runtime",
                runtime_name="Test Runtime",
            ),
            mission_status=_mission_cache(active=mission_active),
            rosbag_adapter=adapter,
        )
    )


def _headers(client):
    token = client.post("/session/login", json={}).json()["session_token"]
    return {"Authorization": f"Bearer {token}"}


def _controller(adapter, now="2026-12-01T14:20:32+00:00"):
    from iii_drone_runtime.api.rosbag import RosbagController

    return RosbagController(adapter=adapter, now=lambda: datetime.fromisoformat(now))


def test_rosbag_status_reports_the_recorders_segment_and_recordings():
    adapter = _FakeRosbagAdapter()
    adapter.record(mission_active=False)
    client = _client(adapter)
    headers = _headers(client)

    status = client.get("/rosbag/status", headers=headers)
    listing = client.get("/rosbags", headers=headers)

    assert status.status_code == 200
    body = status.json()
    assert body["recording"] is True
    assert body["segment"] == "manual"
    assert body["recording_id"] == ACTIVE_ID
    assert body["start_reason"] == "takeoff"
    assert body["flight_id"] == "2026-12-01_14-15-02Z"
    assert body["airborne"] is True
    assert body["topic_count"] == 3
    assert "owner" not in body
    assert [row["recording_id"] for row in body["recordings"]] == [ACTIVE_ID, FINISHED_ID]
    assert body["recordings"][0]["state"] == "recording"
    assert listing.json()["recordings"][0]["state"] == "recording"
    assert listing.json()["recordings"][1]["recording_id"] == FINISHED_ID


def test_status_maps_every_recorder_field():
    adapter = _FakeRosbagAdapter()
    adapter.record(
        segment="inspection-production",
        start_reason="mission_started",
        mission_active=True,
        mission_id="inspection-production",
        custom_operation_active=False,
    )

    state = _controller(adapter).state()

    assert state.source_availability == "available"
    assert state.freshness == "fresh"
    assert state.recording is True
    assert state.segment == "inspection-production"
    assert state.recording_id == ACTIVE_ID
    assert state.output_dir.endswith(ACTIVE_ID)
    assert state.storage_root == "/home/iii/ws/flight-data/sim/rosbags"
    assert state.started_at == "2026-12-01T14:15:02Z"
    assert state.duration_seconds == 330.0
    assert state.start_reason == "mission_started"
    assert state.flight_id == "2026-12-01_14-15-02Z"
    assert state.airborne is True
    assert state.mission_active is True
    assert state.mission_id == "inspection-production"
    assert state.custom_operation_active is False
    assert state.topic_count == 3
    assert state.size_bytes == 2048
    assert state.free_space_bytes == 10 << 30
    assert state.recording_error is None
    # The topic list itself stays out of every state patch.
    assert "topics" not in state.latest["status"]


def test_idle_recorder_reports_no_segment_or_duration():
    adapter = _FakeRosbagAdapter()
    adapter.state.update(flight_id="2026-12-01_14-15-02Z", start_reason="mission_ended")

    state = _controller(adapter).state()

    assert state.recording is False
    assert state.segment is None
    assert state.recording_id is None
    assert state.started_at is None
    assert state.duration_seconds is None
    assert state.start_reason is None
    assert state.topic_count is None
    assert state.size_bytes is None
    assert state.flight_id == "2026-12-01_14-15-02Z"
    assert state.airborne is False
    assert state.recordings[0].state == "finished"


def test_duration_is_measured_from_the_utc_start_time():
    from iii_drone_runtime.api.rosbag import duration_seconds, parse_utc_time

    now = datetime(2026, 12, 1, 14, 20, 32, tzinfo=timezone.utc)
    assert duration_seconds("2026-12-01T14:15:02Z", now) == 330.0
    assert duration_seconds("2026-12-01T14:15:02+00:00", now) == 330.0
    assert duration_seconds("2026-12-01T14:15:02.500Z", now) == 329.5
    # An offset is honoured, not dropped.
    assert duration_seconds("2026-12-01T15:15:02+01:00", now) == 330.0
    # Without an offset the time is UTC by the recorder's contract.
    assert duration_seconds("2026-12-01T14:15:02", now) == 330.0
    # The old recorder's compact local time was read as UTC and gave
    # durations off by the UTC offset; it is refused instead of guessed.
    assert parse_utc_time("20261201_151502") is None
    assert duration_seconds("20261201_151502", now) is None
    assert duration_seconds("", now) is None
    assert duration_seconds("not a time", now) is None
    # A start in the future (clock step) never gives a negative duration.
    assert duration_seconds("2026-12-01T14:30:00Z", now) == 0.0


def test_duration_follows_the_wall_clock():
    adapter = _FakeRosbagAdapter()
    adapter.record(started_at=(datetime.now(timezone.utc) - timedelta(seconds=90)).isoformat())
    from iii_drone_runtime.api.rosbag import RosbagController

    duration = RosbagController(adapter=adapter).state().duration_seconds

    assert 89.0 <= duration <= 95.0


def test_rosbag_status_failure_becomes_actionable_degraded_state():
    from iii_drone_runtime.api.rosbag import RosbagController, recorder_healthy

    class _UnavailableAdapter(_FakeRosbagAdapter):
        def status(self):
            raise RuntimeError("recorder transport lost")

    state = RosbagController(adapter=_UnavailableAdapter()).state()

    assert state.recording is False
    assert state.source_availability == "unavailable"
    assert state.freshness == "stale"
    assert "recorder transport lost" in state.recording_error
    assert state.airborne is None
    assert recorder_healthy(state) is False
    # The recordings on disk are still listed.
    assert [row.recording_id for row in state.recordings] == [FINISHED_ID]


def test_unanswered_status_service_is_unavailable(tmp_path):
    from iii_drone_runtime.api.rosbag import RosbagController, RosRosbagRecorderAdapter, recorder_healthy

    adapter = RosRosbagRecorderAdapter(node_provider=lambda: None, storage_root=str(tmp_path))
    state = RosbagController(adapter=adapter).state()

    assert state.source_availability == "unavailable"
    assert "runtime ROS node is not available" in state.recording_error
    assert recorder_healthy(state) is False


def test_recorder_error_is_reported_and_unhealthy():
    from iii_drone_runtime.api.rosbag import recorder_detail, recorder_healthy

    adapter = _FakeRosbagAdapter()
    adapter.state.update(error="ros2 bag record exited with code 1")
    state = _controller(adapter).state()

    assert state.source_availability == "available"
    assert state.recording_error == "ros2 bag record exited with code 1"
    assert recorder_healthy(state) is False
    assert recorder_detail(state) == "ros2 bag record exited with code 1"

    adapter.state.update(error="")
    adapter.record()
    state = _controller(adapter).state()
    assert recorder_healthy(state) is True
    assert recorder_detail(state) == "recording manual since 2026-12-01T14:15:02Z (takeoff)"


def _write_recording(root, recording_id, *, finished=True, segment_yaml=None, payload=b"x" * 100):
    path = root / recording_id
    path.mkdir(parents=True)
    (path / f"{path.name}_0.mcap").write_bytes(payload)
    if finished:
        (path / "metadata.yaml").write_bytes(b"m")
    if segment_yaml is not None:
        (path / "segment.yaml").write_text(segment_yaml)
    return path


def test_listing_reads_the_dated_segment_layout_newest_first(tmp_path):
    from iii_drone_runtime.api.rosbag import FilesystemRosbagRecorderAdapter

    _write_recording(
        tmp_path,
        "2026-12-01/manual/2026-12-01_14-00-00Z",
        segment_yaml=(
            "segment: manual\n"
            "mission_id: ''\n"
            "flight_id: 2026-12-01_14-00-00Z\n"
            "started_at: '2026-12-01T14:00:00Z'\n"
            "start_reason: takeoff\n"
            "ended_at: 2026-12-01T14:02:10Z\n"
            "end_reason: mission_started\n"
            "profile: sim\n"
            "topics: [/tf, /rosout]\n"
        ),
    )
    _write_recording(
        tmp_path,
        "2026-12-01/inspection-production/2026-12-01_14-02-10Z",
        finished=False,
    )
    _write_recording(tmp_path, "2026-11-30/custom-operation/2026-11-30_09-00-00Z")
    # Not the recorder's layout: legacy flat recordings and stray files.
    (tmp_path / "inspection_20261101_120000").mkdir()
    (tmp_path / "inspection_20261101_120000" / "metadata.yaml").write_bytes(b"m")
    (tmp_path / "notes.txt").write_text("x")

    rows = FilesystemRosbagRecorderAdapter(str(tmp_path)).list_recordings()

    assert [row["recording_id"] for row in rows] == [
        "2026-12-01/inspection-production/2026-12-01_14-02-10Z",
        "2026-12-01/manual/2026-12-01_14-00-00Z",
        "2026-11-30/custom-operation/2026-11-30_09-00-00Z",
    ]
    active, manual, custom = rows
    assert manual == {
        "recording_id": "2026-12-01/manual/2026-12-01_14-00-00Z",
        "date": "2026-12-01",
        "segment": "manual",
        "path": str(tmp_path / "2026-12-01/manual/2026-12-01_14-00-00Z"),
        "state": "finished",
        "started_at": "2026-12-01T14:00:00Z",
        "start_reason": "takeoff",
        "ended_at": "2026-12-01T14:02:10Z",
        "end_reason": "mission_started",
        "flight_id": "2026-12-01_14-00-00Z",
        "mission_id": None,
        "profile": "sim",
        "topic_count": 2,
        "size_bytes": 101 + len(
            (tmp_path / "2026-12-01/manual/2026-12-01_14-00-00Z/segment.yaml").read_bytes()
        ),
    }
    # Without segment.yaml the path gives the segment and start time.
    assert active["state"] == "incomplete"
    assert active["segment"] == "inspection-production"
    assert active["started_at"] == "2026-12-01T14:02:10Z"
    assert active["ended_at"] is None
    assert custom["date"] == "2026-11-30"
    assert custom["state"] == "finished"


def test_listing_marks_the_recording_being_written(tmp_path):
    from iii_drone_runtime.api.rosbag import FilesystemRosbagRecorderAdapter, RosbagController

    recording_id = "2026-12-01/manual/2026-12-01_14-15-02Z"
    _write_recording(tmp_path, recording_id, finished=False)
    _write_recording(tmp_path, "2026-12-01/manual/2026-12-01_13-00-00Z", finished=False)

    class _Adapter(FilesystemRosbagRecorderAdapter):
        def status(self):
            return {"recording": True, "recording_id": recording_id, "segment": "manual"}

    state = RosbagController(adapter=_Adapter(str(tmp_path))).state()

    assert [(row.recording_id, row.state) for row in state.recordings] == [
        (recording_id, "recording"),
        ("2026-12-01/manual/2026-12-01_13-00-00Z", "incomplete"),
    ]


def test_list_command_returns_the_recordings():
    adapter = _FakeRosbagAdapter()
    client = _client(adapter)

    response = client.post(
        "/commands/actions/start",
        headers=_headers(client),
        json={"request_id": "rosbag-list", "command_id": CommandId.ROSBAG_LIST.value},
    ).json()

    assert response["accepted"] is True
    assert response["result"]["recordings"][0]["recording_id"] == FINISHED_ID


def test_recordings_cannot_be_started_or_stopped_from_outside():
    adapter = _FakeRosbagAdapter()
    client = _client(adapter)
    headers = _headers(client)

    for command_id in ("rosbag.start", "rosbag.stop", "rosbag.download"):
        response = client.post(
            "/commands/actions/start",
            headers=headers,
            json={"request_id": command_id, "command_id": command_id},
        )
        assert response.status_code == 404 or response.json()["accepted"] is False, command_id
    assert client.get(f"/rosbags/{FINISHED_ID}/download", headers=headers).status_code == 404
    assert not hasattr(adapter, "start")


def test_finished_recordings_are_measured_once_and_the_active_one_each_listing(tmp_path):
    from iii_drone_runtime.api.rosbag import FilesystemRosbagRecorderAdapter

    now = [0.0]
    adapter = FilesystemRosbagRecorderAdapter(str(tmp_path), clock=lambda: now[0])
    finished_id = "2026-12-01/manual/2026-12-01_14-00-00Z"
    active_id = "2026-12-01/manual/2026-12-01_14-10-00Z"
    finished = _write_recording(tmp_path, finished_id)
    active = _write_recording(tmp_path, active_id, finished=False, payload=b"x" * 10)

    def sizes():
        return {row["recording_id"]: row["size_bytes"] for row in adapter.list_recordings()}

    assert sizes() == {finished_id: 101, active_id: 10}
    with (finished / f"{finished.name}_0.mcap").open("ab") as handle:
        handle.write(b"y" * 50)
    with (active / f"{active.name}_0.mcap").open("ab") as handle:
        handle.write(b"y" * 20)
    # Within the listing TTL the listing is reused.
    assert sizes() == {finished_id: 101, active_id: 10}
    # After it, only the recording still being written is measured again.
    now[0] = 5.0
    assert sizes() == {finished_id: 101, active_id: 30}
    # A changed finished directory (new file) is measured again. Directory
    # timestamps are coarse (a few ms), so make the change visible explicitly.
    (finished / "split_1.mcap").write_bytes(b"z" * 5)
    changed_ns = finished.stat().st_mtime_ns + 1_000_000_000
    os.utime(finished, ns=(changed_ns, changed_ns))
    now[0] = 10.0
    assert sizes() == {finished_id: 156, active_id: 30}
    # Removed recordings leave the listing and the cache.
    import shutil

    shutil.rmtree(finished)
    now[0] = 15.0
    assert sizes() == {active_id: 30}
    assert finished_id not in adapter._finished


def test_ros_adapter_lists_where_the_recorder_reports_it_writes(tmp_path, monkeypatch):
    from iii_drone_runtime.api import rosbag as rosbag_module

    written = tmp_path / "persistent"
    recording_id = "2026-12-01/manual/2026-12-01_14-00-00Z"
    _write_recording(written, recording_id)
    adapter = rosbag_module.RosRosbagRecorderAdapter(node_provider=lambda: None, storage_root=str(tmp_path / "old"))
    assert adapter.list_recordings() == []

    status = SimpleNamespace(recording=False, recording_id="", artifact_root=str(written))
    monkeypatch.setattr(adapter, "_call", lambda *args, **kwargs: status)
    monkeypatch.setattr(rosbag_module, "_response_dict", lambda response: vars(response))
    assert adapter.status()["artifact_root"] == str(written)
    assert [row["recording_id"] for row in adapter.list_recordings()] == [recording_id]


def test_ros_status_response_is_read_field_by_field():
    from iii_drone_runtime.api.rosbag import STATUS_FIELDS, _response_dict

    class _Response:
        __slots__ = tuple(f"_{name}" for name in STATUS_FIELDS)

        def __init__(self):
            for name in STATUS_FIELDS:
                setattr(self, f"_{name}", None)
            self._recording = True
            self._segment = "custom-operation"
            self._topics = ("/tf", "/rosout")

        def __getattr__(self, name):
            return object.__getattribute__(self, f"_{name}")

    result = _response_dict(_Response())

    assert set(result) == set(STATUS_FIELDS)
    assert result["segment"] == "custom-operation"
    assert result["topics"] == ["/tf", "/rosout"]


def test_recordings_are_in_the_profiles_flight_data_tree():
    from iii_drone_runtime.api.flight_data import FLIGHT_DATA_ROOT, ROSBAGS, flight_data_directory

    assert FLIGHT_DATA_ROOT == "/home/iii/ws/flight-data"
    assert str(flight_data_directory("real", ROSBAGS)) == "/home/iii/ws/flight-data/real/rosbags"
    assert str(flight_data_directory("opti_track", ROSBAGS)) == "/home/iii/ws/flight-data/opti_track/rosbags"
    assert str(flight_data_directory("hil", ROSBAGS)) == "/home/iii/ws/flight-data/hil/rosbags"
    assert str(flight_data_directory("simulation", ROSBAGS)) == "/home/iii/ws/flight-data/sim/rosbags"
    assert flight_data_directory(None, ROSBAGS) is None
    assert flight_data_directory("bench", ROSBAGS) is None


def test_the_app_lists_the_profiles_rosbags_directory_until_the_recorder_reports_one(tmp_path):
    root = tmp_path / "flight-data"
    recording_id = "2026-12-01/manual/2026-12-01_14-00-00Z"
    _write_recording(root / "opti_track" / "rosbags", recording_id)
    client = TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="test-runtime",
                profile="opti_track",
                px4_command_transport_enabled=False,
                flight_data_root=str(root),
            ),
            mission_status=_mission_cache(),
        )
    )

    body = client.get("/rosbag/status", headers=_headers(client)).json()

    # No ROS node here: the recorder is unavailable, its directory is not.
    assert body["source_availability"] == "unavailable"
    assert body["storage_root"] == str(root / "opti_track" / "rosbags")
    assert [row["recording_id"] for row in body["recordings"]] == [recording_id]
    # Free space is measured where the recordings go.
    assert body["free_space_bytes"] > 0
    assert body["px4_logs"]["directory"] == str(root / "opti_track" / "px4-logs")


def test_free_space_is_measured_when_the_recorder_does_not_report_it(tmp_path):
    adapter = _FakeRosbagAdapter()
    adapter.state.update(artifact_root=str(tmp_path / "not-yet" / "rosbags"), free_space_bytes=None)

    state = _controller(adapter).state()

    assert state.free_space_bytes is not None and state.free_space_bytes > 0


def test_the_px4_log_stager_state_is_reported_beside_the_recordings():
    from iii_drone_runtime.api.px4_log_stager import Px4LogStager
    from iii_drone_runtime.api.rosbag import RosbagController

    stager = Px4LogStager(root="/home/iii/ws/flight-data", profile="real")
    state = RosbagController(adapter=_FakeRosbagAdapter(), px4_logs=stager.state).state()

    assert state.px4_logs.enabled is True
    assert state.px4_logs.state == "idle"
    assert state.px4_logs.directory == "/home/iii/ws/flight-data/real/px4-logs"
    assert RosbagController(adapter=_FakeRosbagAdapter()).state().px4_logs is None


def test_flight_recorder_preflight_item_is_advisory():
    adapter = _FakeRosbagAdapter()
    adapter.state.update(error="ros2 bag record exited with code 1")
    client = _client(adapter)

    items = {item["key"]: item for item in client.get("/mission/status", headers=_headers(client)).json()["preflight"]["items"]}

    recorder = items["flight_recorder"]
    assert recorder["label"] == "Flight recorder"
    assert recorder["passed"] is False
    assert recorder["hard_gate"] is False
    assert recorder["detail"] == "ros2 bag record exited with code 1"
    assert items["storage"]["passed"] is True
    assert items["storage"]["hard_gate"] is True


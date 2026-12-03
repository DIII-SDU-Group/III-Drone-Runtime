"""The flights list, timelines and segments read from a flight data tree."""

import json
from pathlib import Path

from fastapi.testclient import TestClient
import yaml

from iii_drone_contracts import FlightSummary, FlightTimelineEvent
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.flight_data import (
    FlightTree,
    derive_segments,
    flight_id_start,
    read_timeline,
    valid_flight_id,
)

from flight_data_fakes import DaemonFlightData, daemon_flight_data, flight_data_monitor


class _Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def _flight(root: Path, flight_id: str, *, profile="opti_track", record=None, events=(), bag_bytes=0, px4=()):
    directory = root / profile / flight_id[:10] / flight_id
    (directory / "rosbag").mkdir(parents=True)
    if bag_bytes:
        (directory / "rosbag" / "bag_0.mcap").write_bytes(b"x" * bag_bytes)
    (directory / "px4").mkdir()
    for name, size in px4:
        (directory / "px4" / name).write_bytes(b"u" * size)
    (directory / "logs" / "journal").mkdir(parents=True)
    data = {"id": flight_id, "profile": profile, "started_at": flight_id_start(flight_id), **(record or {})}
    (directory / "flight.yaml").write_text(yaml.safe_dump(data), encoding="utf-8")
    with (directory / "timeline.jsonl").open("w", encoding="utf-8") as handle:
        for event in events:
            handle.write(json.dumps(event) + "\n")
    return directory


def _event(t, name, **fields):
    return {"t": f"2026-12-02T{t}Z", "event": name, **fields}


# -- the flights list --------------------------------------------------------------


def test_the_rosbag_size_covers_every_bag_folder(tmp_path):
    flight = _flight(tmp_path, "2026-12-03_15-11-15Z", record={"ended_at": "2026-12-03T15:12:32Z"}, bag_bytes=100)
    (flight / "rosbag_2").mkdir()
    (flight / "rosbag_2" / "rosbag_2_0.mcap").write_bytes(b"x" * 1000)
    flights = FlightTree(root=tmp_path, profile="opti_track").list_flights()
    assert flights[0].rosbag_size_bytes == 1100


def test_flights_are_listed_newest_first_with_their_record_and_sizes(tmp_path):
    _flight(
        tmp_path,
        "2026-12-01_09-00-00Z",
        record={"ended_at": "2026-12-01T09:30:00Z", "end_reason": "cut", "next": "2026-12-02_13-40-02Z", "flown": False},
    )
    _flight(
        tmp_path,
        "2026-12-02_13-40-02Z",
        record={
            "ended_at": "2026-12-02T14:02:10Z",
            "end_reason": "cut",
            "next": "2026-12-02_14-02-10Z",
            "flown": True,
            "takeoffs": 2,
            "airborne_seconds": 412.5,
            "missions": ["opti-track-hover", "opti-track-maneuvers"],
            "custom_operations": 1,
            "px4_logs": [
                {"file": "2026-12-02_13-41-00Z.ulg", "size": 100, "state": "staged"},
                {"file": "2026-12-02_13-55-00Z.ulg", "size": 200, "state": "downloading"},
            ],
        },
        bag_bytes=1000,
        px4=[("2026-12-02_13-41-00Z.ulg", 100)],
    )
    _flight(tmp_path, "2026-12-02_14-02-10Z", bag_bytes=10)
    # Two flights in one second: "_2" sorts after its twin.
    _flight(tmp_path, "2026-12-01_09-00-00Z_2", record={"ended_at": "2026-12-01T09:31:00Z", "flown": False})
    (tmp_path / "opti_track" / "2026-12-02" / "not-a-flight").mkdir()
    (tmp_path / "opti_track" / "unknown" / "px4").mkdir(parents=True)

    flights = FlightTree(root=tmp_path, profile="opti_track").list_flights(open_flight_id="2026-12-02_14-02-10Z")

    assert [flight.id for flight in flights] == [
        "2026-12-02_14-02-10Z",
        "2026-12-02_13-40-02Z",
        "2026-12-01_09-00-00Z_2",
        "2026-12-01_09-00-00Z",
    ]
    open_flight, flown, *_ = flights
    assert open_flight.open is True and open_flight.cut_off is False and open_flight.ended_at is None
    assert open_flight.flown is None  # undecided while open
    assert flown.open is False and flown.cut_off is False and flown.flown is True
    assert (flown.takeoffs, flown.airborne_seconds, flown.custom_operations) == (2, 412.5, 1)
    assert flown.missions == ["opti-track-hover", "opti-track-maneuvers"]
    assert [(log.file, log.size, log.state) for log in flown.px4_logs] == [
        ("2026-12-02_13-41-00Z.ulg", 100, "staged"),
        ("2026-12-02_13-55-00Z.ulg", 200, "downloading"),
    ]
    assert flown.rosbag_size_bytes == 1000
    assert flown.size_bytes >= 1100  # bag, PX4 log, record, timeline
    assert flown.started_at == "2026-12-02T13:40:02Z"
    assert flown.date == "2026-12-02" and flown.profile == "opti_track"
    assert flights[3].flown is False


def test_a_closed_flight_without_an_end_is_cut_off(tmp_path):
    # The daemon restarted (deploy): the old flight never got an end.
    _flight(tmp_path, "2026-12-02_10-00-00Z", record={"next": "2026-12-02_11-00-00Z"})
    _flight(tmp_path, "2026-12-02_11-00-00Z", record={"start_reason": "daemon_start"})
    tree = FlightTree(root=tmp_path, profile="opti_track")

    flights = tree.list_flights(open_flight_id="2026-12-02_11-00-00Z")
    assert [(flight.id, flight.open, flight.cut_off) for flight in flights] == [
        ("2026-12-02_11-00-00Z", True, False),
        ("2026-12-02_10-00-00Z", False, True),
    ]
    assert flights[0].start_reason == "daemon_start"
    # Without the daemon's word the newest flight without an end or a next
    # one counts as open.
    unknown = tree.list_flights(open_flight_id=None)
    assert [(flight.open, flight.cut_off) for flight in unknown] == [(True, False), (False, True)]


def test_a_closed_flight_is_measured_once_until_its_folders_change(tmp_path, monkeypatch):
    import iii_drone_runtime.api.flight_data as flight_data

    closed = _flight(tmp_path, "2026-12-02_10-00-00Z", record={"ended_at": "2026-12-02T10:30:00Z"}, bag_bytes=5)
    _flight(tmp_path, "2026-12-02_10-30-00Z", bag_bytes=5)
    measured = []
    real_size = flight_data.directory_size
    monkeypatch.setattr(flight_data, "directory_size", lambda path: measured.append(Path(path)) or real_size(path))
    clock = _Clock()
    tree = FlightTree(root=tmp_path, profile="opti_track", listing_ttl_seconds=5.0, clock=clock)

    tree.list_flights()
    closed_reads = lambda: sum(1 for path in measured if closed in (path, path.parent))  # noqa: E731
    assert closed_reads() == 2  # its bag and the whole folder
    tree.list_flights()
    clock.now += 10.0
    tree.list_flights()
    assert closed_reads() == 2  # cached: listing reused, then folders unchanged
    # A PX4 log arriving changes its px4/ folder: measured again.
    (closed / "px4" / "2026-12-02_10-01-00Z.ulg").write_bytes(b"u" * 64)
    clock.now += 10.0
    flights = {flight.id: flight for flight in tree.list_flights()}
    assert closed_reads() == 4
    assert flights[closed.name].size_bytes >= 64 + 5


def test_a_missing_profile_or_tree_lists_nothing(tmp_path):
    assert FlightTree(root=tmp_path / "missing", profile="real").list_flights() == []
    assert FlightTree(root=tmp_path, profile=None).list_flights() == []
    tree = FlightTree(root=tmp_path, profile="sim")
    assert tree.flight_directory("../../etc") is None
    assert tree.flight_directory("2026-12-02_10-00-00Z") == tmp_path / "sim" / "2026-12-02" / "2026-12-02_10-00-00Z"
    assert valid_flight_id("2026-12-02_10-00-00Z_3") and not valid_flight_id("2026-12-02")


def test_the_tree_follows_the_root_and_profile_the_daemon_reports(tmp_path):
    _flight(tmp_path / "other", "2026-12-02_10-00-00Z", profile="hil")
    tree = FlightTree(root=tmp_path, profile="sim")
    assert tree.list_flights() == []
    tree.locate(root=str(tmp_path / "other"), profile="hil")
    assert [flight.id for flight in tree.list_flights()] == ["2026-12-02_10-00-00Z"]


# -- timelines and segments ----------------------------------------------------------


FLOWN_EVENTS = [
    _event("14:02:10", "flight_opened", reason="cut", previous="2026-12-02_13-40-02Z"),
    _event("14:02:11", "recording_started", bag="rosbag"),
    _event("14:03:01", "armed"),
    _event("14:03:05", "takeoff"),
    _event("14:03:30", "mission_started", mission_id="opti-track-hover"),
    _event("14:05:30", "mission_ended", mission_id="opti-track-hover", result="succeeded"),
    _event("14:06:00", "landed"),
    _event("14:06:02", "disarmed"),
    _event("14:06:30", "armed"),
    _event("14:06:35", "takeoff"),
    _event("14:06:40", "custom_operation_started", operation_id="hover"),
    _event("14:07:40", "custom_operation_ended", operation_id="hover"),
    _event("14:08:00", "landed"),
    _event("14:08:02", "disarmed"),
    _event("14:08:03", "auto_stop", stopped=["pl_mapper"], kept=["tf"]),
    _event("14:08:03", "flight_closed", reason="cut"),
]


def _segments(events, **summary):
    parsed = [
        FlightTimelineEvent(t=event["t"], event=event["event"], fields={k: v for k, v in event.items() if k not in ("t", "event")})
        for event in events
    ]
    return derive_segments(parsed, FlightSummary(id="2026-12-02_14-02-10Z", started_at="2026-12-02T14:02:10Z", **summary))


def test_segments_are_ground_airborne_stretches_missions_and_operations():
    segments = _segments(FLOWN_EVENTS, ended_at="2026-12-02T14:08:03Z")

    assert [(segment.kind, segment.label, segment.start[11:19], segment.end[11:19]) for segment in segments] == [
        ("ground", "Ground before first arm", "14:02:10", "14:03:01"),
        ("airborne", "Airborne 1", "14:03:05", "14:06:00"),
        ("mission", "Mission opti-track-hover", "14:03:30", "14:05:30"),
        ("airborne", "Airborne 2", "14:06:35", "14:08:00"),
        ("custom_operation", "Custom operation hover", "14:06:40", "14:07:40"),
    ]
    assert segments[0].duration_seconds == 51.0
    assert segments[2].details == {"mission_id": "opti-track-hover", "result": "succeeded"}
    assert segments[4].details == {"operation_id": "hover"}


def test_an_open_flights_running_stretches_have_no_end():
    events = [
        _event("14:02:10", "flight_opened", reason="iii_boot"),
        _event("14:03:01", "armed"),
        _event("14:03:05", "takeoff"),
        _event("14:03:30", "mission_started", mission_id="opti-track-hover"),
    ]
    segments = _segments(events, open=True)
    assert [(segment.kind, segment.end) for segment in segments] == [
        ("ground", "2026-12-02T14:03:01Z"),
        ("airborne", None),
        ("mission", None),
    ]
    assert segments[1].details == {"running": True}


def test_a_mission_held_through_a_disarm_ends_with_the_flight():
    # Disarmed on the line to charge: the mission holds the flight open.
    events = [
        _event("14:02:10", "flight_opened", reason="cut"),
        _event("14:03:01", "armed"),
        _event("14:03:05", "takeoff"),
        _event("14:03:30", "mission_started", mission_id="inspection"),
        _event("14:10:00", "disarmed"),
        _event("14:10:00", "cut_held", reason="mission"),
    ]
    segments = _segments(events, ended_at="2026-12-02T14:20:00Z")
    airborne = next(segment for segment in segments if segment.kind == "airborne")
    mission = next(segment for segment in segments if segment.kind == "mission")
    assert airborne.end == mission.end == "2026-12-02T14:20:00Z"
    assert mission.details == {"mission_id": "inspection", "ended_by": "flight end"}


def test_a_never_armed_flight_is_all_ground():
    events = [_event("14:02:10", "flight_opened", reason="iii_boot"), _event("14:30:00", "flight_closed", reason="shutdown")]
    segments = _segments(events)
    assert [(segment.kind, segment.label, segment.end) for segment in segments] == [
        ("ground", "Ground (never armed)", "2026-12-02T14:30:00Z")
    ]


def test_a_timeline_skips_lines_it_cannot_read(tmp_path):
    path = tmp_path / "timeline.jsonl"
    path.write_text(
        json.dumps(_event("14:02:10", "flight_opened", reason="cut"))
        + "\n{not json\n"
        + json.dumps({"t": "2026-12-02T14:03:00Z"})
        + "\n\n"
        + json.dumps(_event("14:03:01", "armed"))
        + '\n{"t": "2026-12-02T14:03:02Z", "eve',  # cut by a power loss
        encoding="utf-8",
    )
    events, unreadable = read_timeline(path)
    assert [event.event for event in events] == ["flight_opened", "armed"]
    assert events[0].fields == {"reason": "cut"}
    assert unreadable == 3
    assert read_timeline(tmp_path / "missing.jsonl") == ([], 0)


# -- routes -------------------------------------------------------------------------------


def _client(tmp_path, **status):
    reader = DaemonFlightData(daemon_flight_data(root=str(tmp_path), profile="opti_track", **status))
    app = create_app(
        settings=RuntimeApiSettings(runtime_id="t", runtime_name="T", profile="opti_track", flight_data_root=str(tmp_path)),
        flight_data_monitor=flight_data_monitor(reader=reader, root=tmp_path),
    )
    return TestClient(app), reader


def test_the_flights_and_a_flights_timeline_are_served(tmp_path):
    _flight(tmp_path, "2026-12-02_13-40-02Z", record={"ended_at": "2026-12-02T14:02:10Z", "flown": False})
    _flight(tmp_path, "2026-12-02_14-02-10Z", events=FLOWN_EVENTS[:5])
    client, _reader = _client(tmp_path)

    flights = client.get("/flight-data/flights").json()["flights"]
    assert [(flight["id"], flight["open"], flight["flown"]) for flight in flights] == [
        ("2026-12-02_14-02-10Z", True, None),
        ("2026-12-02_13-40-02Z", False, False),
    ]
    timeline = client.get("/flight-data/flights/2026-12-02_14-02-10Z/timeline")
    assert timeline.status_code == 200
    body = timeline.json()
    assert body["flight"]["id"] == "2026-12-02_14-02-10Z" and body["flight"]["open"] is True
    assert [event["event"] for event in body["events"]] == ["flight_opened", "recording_started", "armed", "takeoff", "mission_started"]
    assert [(segment["kind"], segment["end"]) for segment in body["segments"]] == [
        ("ground", "2026-12-02T14:03:01Z"),
        ("airborne", None),
        ("mission", None),
    ]
    assert client.get("/flight-data/flights/2026-12-02_09-00-00Z/timeline").status_code == 404
    assert client.get("/flight-data/flights/not-a-flight/timeline").status_code == 400
    assert client.get("/flight-data/flights/..%2F..%2Fetc/timeline").status_code in (400, 404)


def test_the_flight_data_status_carries_the_daemon_object_and_the_flights(tmp_path):
    _flight(tmp_path, "2026-12-02_14-02-10Z")
    client, reader = _client(tmp_path)

    state = client.get("/flight-data/status").json()
    assert state["source_availability"] == "available" and state["freshness"] == "fresh"
    assert state["flight"]["id"] == "2026-12-02_14-02-10Z"
    assert state["recording"]["active"] is True and state["recording"]["topic_count"] == 31
    assert state["px4_link"]["connected"] is True
    assert state["px4_log"]["blocking"] is False
    assert state["auto_stop"]["enabled"] is True
    assert state["storage"]["free_bytes"] == 50_000_000_000
    assert [flight["id"] for flight in state["flights"]] == ["2026-12-02_14-02-10Z"]

    reader.error = "No response from system daemon."
    assert client.get("/cli/flight-data/status").json()["available"] is False

"""The daemon's flight data status in the Runtime API: mapping, events, gates."""

from types import SimpleNamespace

from fastapi.testclient import TestClient

from iii_drone_contracts import CommandId, TelemetryFieldState, VehicleDomainState
from iii_drone_contracts.envelopes import Freshness, SourceAvailability
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.flight_data import FlightTree
from iii_drone_runtime.api.flight_data_monitor import FlightDataMonitor, format_eta, px4_log_download_message
from iii_drone_runtime.api.px4_adapter import PersistentPx4CommandAdapter

from arming_fakes import arming_holds as fake_arming_holds
from flight_data_fakes import DaemonFlightData, blocking_px4_log, daemon_flight_data, flight_data_monitor
from test_px4_adapter import _FakeSystem


class _Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


BLOCKING_MESSAGE = (
    "PX4 log still downloading: 2026-12-02_14-03-01Z.ulg, 40 % of 16.0 MB, about 42 s left; "
    "try again once it is done ('iii flight-data status')"
)


# -- mapping ---------------------------------------------------------------------------


def test_the_domain_carries_the_daemons_status():
    monitor = flight_data_monitor(daemon_flight_data(px4_log=blocking_px4_log()))
    monitor.refresh()

    state = monitor.state()

    assert state.source_availability == "available" and state.freshness == "fresh"
    assert state.source_label == "system_daemon"
    assert state.flight.id == "2026-12-02_14-02-10Z" and state.flight.cut_hold is None
    assert state.recording.active is True and state.recording.bag_dir.endswith("/rosbag")
    assert state.px4_link.landed_state == "on_ground"
    assert state.px4_log.blocking is True and state.px4_log.eta_seconds == 42.0
    assert "auto_stop" not in state.model_dump()
    assert state.storage.min_free_bytes == 15_000_000_000


def test_an_unanswering_daemon_is_an_unavailable_domain_and_goes_stale():
    clock = _Clock()
    reader = DaemonFlightData(error="No response from system daemon.")
    monitor = flight_data_monitor(reader=reader, clock=clock)

    assert monitor.refresh() is None
    state = monitor.state()
    assert state.source_availability == "unavailable"
    assert state.error_reason == "No response from system daemon."
    assert state.px4_log is None
    assert monitor.cli_status() == {"available": False, "error": "No response from system daemon."}

    reader.error = None
    monitor.refresh()
    assert monitor.state().source_availability == "available"
    clock.now += 10.0  # no read for longer than the stale window
    assert monitor.status() is None
    assert monitor.state().source_availability == "unavailable"


def test_a_newer_daemons_extra_fields_are_ignored_but_passed_to_the_cli():
    reader = DaemonFlightData(daemon_flight_data(px4_log={"queue": ["a"]}, a_newer_part={"x": 1}))
    monitor = flight_data_monitor(reader=reader)
    assert monitor.cli_status()["a_newer_part"] == {"x": 1}
    assert monitor.state().px4_log.state == "idle"


def test_a_reply_that_is_not_an_object_is_an_error():
    monitor = FlightDataMonitor(status_reader=lambda: ["not", "an", "object"], tree=FlightTree(root="/nonexistent"))
    assert monitor.refresh() is None
    assert "not an object" in monitor.error()
    # A daemon client without the command (an older daemon client) too.
    assert FlightDataMonitor(status_reader=None, tree=FlightTree(root="/nonexistent")).refresh() is None


# -- gates -----------------------------------------------------------------------------


def test_the_blocking_reason_names_the_file_progress_and_time_left():
    assert px4_log_download_message(blocking_px4_log()) == BLOCKING_MESSAGE
    assert px4_log_download_message({}) == "PX4 log still downloading; try again once it is done ('iii flight-data status')"
    assert format_eta(42) == "42 s" and format_eta(125) == "2 min 05 s" and format_eta(3720) == "1 h 02 min"
    assert format_eta(None) is None and format_eta(-1) is None

    reader = DaemonFlightData(daemon_flight_data(px4_log=blocking_px4_log()))
    clock = _Clock()
    monitor = flight_data_monitor(reader=reader, clock=clock)
    # A gate reads the daemon itself when the status is old.
    assert monitor.px4_log_blocking_reason() == BLOCKING_MESSAGE
    assert reader.reads == 1
    assert monitor.px4_log_blocking_reason() == BLOCKING_MESSAGE
    assert reader.reads == 1  # fresh enough
    reader.status["px4_log"]["blocking"] = False  # back-fill only
    clock.now += 2.0
    assert monitor.px4_log_blocking_reason() is None
    # An unanswering daemon blocks nothing here, and is not asked at every call.
    reader.error = "timeout"
    clock.now += 5.0
    assert monitor.px4_log_blocking_reason() is None
    reads = reader.reads
    assert monitor.px4_log_blocking_reason() is None
    assert reader.reads == reads


def _vehicle(armed=False, in_air=False):
    fields = {
        name: TelemetryFieldState(
            value=value, source="test", freshness=Freshness.FRESH, source_availability=SourceAvailability.AVAILABLE
        )
        for name, value in (("armed", armed), ("in_air", in_air))
    }
    return VehicleDomainState(
        freshness=Freshness.FRESH,
        source_availability=SourceAvailability.AVAILABLE,
        armed=armed,
        in_air=in_air,
        nav_state="hold",
        telemetry_fields=fields,
    )


class _Baseline:
    def __init__(self):
        self.applied = 0

    def apply(self):
        self.applied += 1
        return {"changed": ["MPC_XY_VEL_MAX"], "rebooted": True, "matches": True}

    def state(self):
        return {"matches": False}

    def rejection_reason(self):
        return None


def test_the_baseline_apply_and_its_reboot_wait_for_the_newest_px4_log():
    reader = DaemonFlightData(daemon_flight_data(px4_log=blocking_px4_log()))
    baseline = _Baseline()
    app = create_app(
        settings=RuntimeApiSettings(runtime_id="t", runtime_name="T", profile="opti_track"),
        flight_data_monitor=flight_data_monitor(reader=reader),
        px4_parameter_baseline=baseline,
        px4_state_provider=SimpleNamespace(state=_vehicle, dangerous_command_rejection_reason=lambda: None),
        arming_holds=fake_arming_holds(),
    )
    client = TestClient(app)

    refused = client.post("/cli/px4/parameter-baseline/apply").json()
    assert refused == {"accepted": False, "message": BLOCKING_MESSAGE, "result": {}}
    assert baseline.applied == 0

    reader.status["px4_log"] = {**blocking_px4_log(), "blocking": False}
    app.state.flight_data.refresh()
    accepted = client.post("/cli/px4/parameter-baseline/apply").json()
    assert accepted["accepted"] is True and baseline.applied == 1


def test_the_baseline_apply_writes_nothing_without_a_reachable_arming_authority():
    """PX4 parameters are never written unheld: an unreachable authority refuses the apply."""
    reader = DaemonFlightData(daemon_flight_data())
    baseline = _Baseline()
    holds = fake_arming_holds(reachable=False)
    app = create_app(
        settings=RuntimeApiSettings(runtime_id="t", runtime_name="T", profile="opti_track"),
        flight_data_monitor=flight_data_monitor(reader=reader),
        px4_parameter_baseline=baseline,
        px4_state_provider=SimpleNamespace(state=_vehicle, dangerous_command_rejection_reason=lambda: None),
        arming_holds=holds,
    )
    refused = TestClient(app).post("/cli/px4/parameter-baseline/apply").json()
    assert refused["accepted"] is False
    assert refused["message"].startswith("arming cannot be held for PX4 parameter baseline being written")
    assert baseline.applied == 0 and holds.wanted() == {}


def test_flight_commands_are_never_blocked_by_a_px4_log_download():
    system = _FakeSystem()
    adapter = PersistentPx4CommandAdapter(
        endpoint="127.0.0.1:50051", system_factory=lambda endpoint: system, reconnect_backoff_seconds=0.01
    )
    reader = DaemonFlightData(daemon_flight_data(px4_log=blocking_px4_log()))
    app = create_app(
        settings=RuntimeApiSettings(runtime_id="t", runtime_name="T"),
        px4_adapter=adapter,
        flight_data_monitor=flight_data_monitor(reader=reader),
    )
    with TestClient(app) as client:
        app.state.flight_data.refresh()
        assert app.state.flight_data.px4_log_blocking_reason() == BLOCKING_MESSAGE
        hold = client.post(
            "/commands/actions/start",
            json={"request_id": "px4-hold", "command_id": CommandId.PX4_HOLD.value},
        ).json()
    assert hold["accepted"] is True, hold
    assert system.commands == ["hold"]


# -- operator events ---------------------------------------------------------------------


def _watch(status=None):
    events = []
    reader = DaemonFlightData(status or daemon_flight_data())
    monitor = flight_data_monitor(reader=reader, events=events)
    monitor.refresh()  # the baseline: no events
    return monitor, reader, events


def test_the_first_read_is_a_baseline_and_flights_opening_and_closing_are_events():
    monitor, reader, events = _watch()
    assert events == []
    reader.status["flight"] = {**reader.status["flight"], "cut_hold": "mission"}
    monitor.refresh()
    reader.status["flight"] = {
        **reader.status["flight"],
        "id": "2026-12-02_14-12-40Z",
        "start_reason": "cut",
        "cut_hold": None,
    }
    monitor.refresh()
    assert [(category, message) for category, message, _severity, _details in events] == [
        ("flight_data", "Disarmed during a mission: the flight stays open until the mission ends"),
        ("flight_data", "Flight 2026-12-02_14-02-10Z closed (not flown)"),
        ("flight_data", "Flight 2026-12-02_14-12-40Z opened (cut)"),
    ]


def test_px4_log_download_changes_are_px4_logs_events():
    monitor, reader, events = _watch()
    reader.status["px4_log"] = blocking_px4_log()
    monitor.refresh()
    reader.status["px4_log"] = {
        **blocking_px4_log(),
        "blocking": False,
        "state": "idle",
        "last_pulled": {"file": "2026-12-02_14-03-01Z.ulg", "flight_id": "2026-12-02_14-02-10Z",
                        "size_bytes": 16_000_000, "at": "2026-12-02T14:20:00Z"},
    }
    monitor.refresh()
    reader.status["px4_log"] = {**reader.status["px4_log"], "last_error": "size mismatch", "missing_count": 1,
                                "warning": "1 PX4 log(s) still on PX4 may be deleted at PX4's next boot"}
    monitor.refresh()
    assert [(category, severity, message) for category, message, severity, _details in events] == [
        (
            "px4_logs",
            "warning",
            "PX4 log download in progress: arming is denied until it ends "
            "(restart, shutdown and a mission start wait for it)",
        ),
        ("px4_logs", "info", "PX4 log 2026-12-02_14-03-01Z.ulg pulled into flight 2026-12-02_14-02-10Z"),
        ("px4_logs", "info", "PX4 log download ended: arming is allowed again"),
        ("px4_logs", "warning", "1 PX4 log(s) still on PX4 may be deleted at PX4's next boot"),
        ("px4_logs", "warning", "1 PX4 log(s) no longer on PX4 before they were pulled (missing)"),
        ("px4_logs", "warning", "PX4 log error: size mismatch"),
    ]


def test_a_download_request_goes_to_the_daemon():
    calls = []
    monitor = flight_data_monitor(daemon_flight_data())
    monitor._requester = lambda flights, all_flights: calls.append((flights, all_flights)) or {
        "ok": True, "result": {"request": {"id": "1", "flights": flights, "state": "queued"}}}
    assert monitor.request_px4_download(["2026-12-02_14-02-10Z"])["ok"] is True
    assert calls == [(["2026-12-02_14-02-10Z"], False)]
    monitor._requester = lambda flights, all_flights: {"ok": False, "code": "PX4_LOG_DOWNLOAD_REFUSED",
                                                        "error": "the aircraft is armed"}
    assert monitor.request_px4_download([], all_flights=True)["error"] == "the aircraft is armed"
    monitor._requester = None
    assert monitor.request_px4_download([])["ok"] is False


def test_a_request_naming_px4_logs_or_only_listing_goes_to_the_daemon():
    calls = []
    monitor = flight_data_monitor(daemon_flight_data())
    monitor._requester = lambda flights, all_flights, **options: calls.append((flights, all_flights, options)) or {
        "ok": True, "result": {"request": {"id": "1", "flights": flights, "state": "queued"}}}
    assert monitor.request_px4_download([], px4_logs=[{"kind": "latest_flown"}])["ok"] is True
    assert monitor.request_px4_download([], list_logs=True)["ok"] is True
    assert calls == [([], False, {"px4_logs": [{"kind": "latest_flown"}]}), ([], False, {"list_logs": True})]


def test_the_daemons_recording_and_link_changes_are_events():
    monitor, reader, events = _watch()
    reader.status["recording"] = {**reader.status["recording"], "error": "ros2 bag record exited"}
    reader.status["px4_link"] = {**reader.status["px4_link"], "connected": False, "error": "no heartbeat"}
    monitor.refresh()
    monitor.refresh()  # nothing new
    by_category = {category: (message, severity, details) for category, message, severity, details in events}
    assert len(events) == 2
    assert by_category["recording"][:2] == ("Recording error: ros2 bag record exited", "warning")
    assert by_category["px4_link"][:2] == ("The daemon lost the PX4 link: no heartbeat", "warning")


def test_losing_and_regaining_the_daemon_are_events_once():
    monitor, reader, events = _watch()
    reader.error = "No response from system daemon."
    monitor.refresh()
    monitor.refresh()
    reader.error = None
    monitor.refresh()
    assert [message for _category, message, _severity, _details in events] == [
        "Flight data status unavailable: No response from system daemon.",
        "Flight data status available again",
    ]


def test_the_lifecycle_tick_publishes_the_flight_data_domain_and_its_events():
    reader = DaemonFlightData(daemon_flight_data(profile="real"))
    app = create_app(
        settings=RuntimeApiSettings(runtime_id="t", runtime_name="T", profile="real"),
        flight_data_monitor=flight_data_monitor(reader=reader),
    )
    client = TestClient(app)
    app.state.observe_iii_lifecycle()
    reader.status["px4_log"] = {**reader.status["px4_log"], "missing_count": 2}
    app.state.observe_iii_lifecycle()

    events = client.get("/events/recent").json()
    assert any(event["category"] == "px4_logs" and "missing" in event["message"] for event in events)
    with client.websocket_connect("/ws") as websocket:
        snapshot = websocket.receive_json()["payload"]
    assert snapshot["flight_data"]["px4_log"]["missing_count"] == 2
    assert "auto_stop" not in snapshot["flight_data"]
    assert "rosbag" not in snapshot
    assert "auto_stop" not in client.get("/system/health").json()


# -- a planned flight controller reboot ---------------------------------------------------


def _reboot(state="sending", *, active=True, elapsed=1.0, **fields):
    """As Supervision's Px4Rebooter reports it (``px4_reboot`` in the status)."""
    return {
        "active": active, "state": state, "id": 1, "requested_at": "2026-12-03T19:20:00Z", "forced": False,
        "overridden": [], "seconds": None, "link_dropped_after_seconds": None, "heartbeat_after_seconds": None,
        "parameters_after_seconds": None, "clock": None, "error": None, "detail": state,
        **({"elapsed_seconds": elapsed} if active else {}), **fields,
    }


def _link(connected, error=None):
    return {"connected": connected, "armed": None if not connected else False,
            "in_air": None if not connected else False, "landed_state": None, "error": error}


def _messages(events):
    return [(category, severity, message) for category, message, severity, _details in events]


def test_a_planned_reboot_drops_the_link_without_a_warning():
    monitor, reader, events = _watch()
    reader.status["px4_reboot"] = _reboot("sending")
    monitor.refresh()
    reader.status["px4_reboot"] = _reboot("returning", elapsed=3.0, link_dropped_after_seconds=1.2)
    reader.status["px4_link"] = _link(False, "PX4 heartbeat lost")
    monitor.refresh()
    # The listing as PX4 comes back fails once: not an alarm during the reboot.
    reader.status["px4_log"] = {**reader.status["px4_log"], "last_error": "listing PX4's logs failed: timeout"}
    reader.status["px4_reboot"] = _reboot("parameters", elapsed=30.0, link_dropped_after_seconds=1.2,
                                          heartbeat_after_seconds=29.0)
    reader.status["px4_link"] = _link(True)
    monitor.refresh()
    reader.status["px4_reboot"] = _reboot("done", active=False, seconds=34.0, heartbeat_after_seconds=29.0)
    monitor.refresh()
    monitor.refresh()  # nothing new

    assert _messages(events) == [
        ("px4_reboot", "info", "Flight controller reboot requested: PX4's link drops and returns as part of it"),
        ("px4_link", "info", "PX4's link dropped: the flight controller is rebooting (planned, link dropped, "
                             "waiting for PX4's heartbeat)"),
        ("px4_logs", "info", "PX4 log error while the flight controller reboots: listing PX4's logs failed: timeout"),
        ("px4_link", "info", "PX4's heartbeat is back after the reboot"),
        ("px4_reboot", "info", "Flight controller reboot done: PX4 is back with its parameters after 34 s"),
    ]
    assert all(severity == "info" for _category, _message, severity, _details in events)
    state = monitor.state()
    assert state.px4_reboot.state == "done" and state.px4_reboot.seconds == 34.0
    assert state.px4_reboot.timeout_seconds == 180.0 and state.px4_reboot.overdue is False


def test_the_link_returning_as_the_reboot_finishes_is_still_the_reboots():
    monitor, reader, events = _watch(daemon_flight_data(px4_link=_link(False), px4_reboot=_reboot("returning")))
    reader.status["px4_link"] = _link(True)
    reader.status["px4_reboot"] = _reboot("done", active=False, seconds=20.0)
    monitor.refresh()
    assert _messages(events) == [
        ("px4_link", "info", "PX4's heartbeat is back after the reboot"),
        ("px4_reboot", "info", "Flight controller reboot done: PX4 is back with its parameters after 20 s"),
    ]


def test_a_failed_reboot_warns_and_names_the_missing_link():
    monitor, reader, events = _watch(daemon_flight_data(px4_reboot=_reboot("rebooting")))
    reader.status["px4_link"] = _link(False, "PX4 heartbeat lost")
    reader.status["px4_reboot"] = _reboot("returning", elapsed=10.0)
    monitor.refresh()
    error = "PX4's heartbeat did not return within 120 s of the reboot; check the flight controller (power, link), or power-cycle it"
    reader.status["px4_reboot"] = _reboot("failed", active=False, seconds=121.0, error=error)
    monitor.refresh()

    assert _messages(events)[0][1] == "info"  # the drop itself was the reboot's
    assert _messages(events)[1:] == [
        ("px4_reboot", "warning", f"Flight controller reboot failed after 121 s: {error}; the daemon has no PX4 "
                                  "link: PX4 heartbeat lost"),
    ]


def test_a_reboot_that_failed_with_the_link_up_warns():
    monitor, reader, events = _watch(daemon_flight_data(px4_reboot=_reboot("rebooting")))
    reader.status["px4_reboot"] = _reboot("failed", active=False, seconds=5.0,
                                          error="PX4 did not take the reboot: command denied")
    monitor.refresh()
    assert _messages(events) == [
        ("px4_reboot", "warning", "Flight controller reboot failed after 5 s: PX4 did not take the reboot: command denied"),
    ]


def test_an_overdue_reboot_warns_and_its_link_loss_is_a_fault_again():
    monitor, reader, events = _watch(daemon_flight_data(px4_link=_link(False), px4_reboot=_reboot("returning", elapsed=170.0)))
    reader.status["px4_reboot"] = _reboot("returning", elapsed=181.0)
    monitor.refresh()
    monitor.refresh()  # once
    assert _messages(events) == [
        ("px4_reboot", "warning", "The flight controller reboot has run 181 s (timeout 180 s) and PX4 is not back "
                                  "(link dropped, waiting for PX4's heartbeat); check the flight controller "
                                  "(power, link) or power-cycle it"),
    ]
    assert monitor.state().px4_reboot.overdue is True
    # Past the timeout a lost link is a lost link.
    assert monitor.px4_reboot().planned_link_loss is False


def test_a_link_lost_without_a_reboot_or_after_it_still_warns():
    monitor, reader, events = _watch(daemon_flight_data(px4_reboot=_reboot("done", active=False, seconds=30.0)))
    reader.status["px4_link"] = _link(False, "no heartbeat")
    monitor.refresh()
    assert _messages(events) == [("px4_link", "warning", "The daemon lost the PX4 link: no heartbeat")]
    # An older daemon without px4_reboot: as before.
    status = daemon_flight_data()
    status.pop("px4_reboot", None)
    monitor, reader, events = _watch(status)
    reader.status["px4_link"] = _link(False)
    monitor.refresh()
    assert _messages(events) == [("px4_link", "warning", "The daemon lost the PX4 link")]


def test_the_vehicle_state_names_a_running_reboot_and_stays_refused():
    reader = DaemonFlightData(daemon_flight_data(profile="real", px4_link=_link(False),
                                                 px4_reboot=_reboot("returning", elapsed=12.0)))
    lost = _vehicle()
    lost.freshness = Freshness.STALE
    lost.source_availability = SourceAvailability.DEGRADED
    lost.degraded_reason = "PX4 MAVSDK connection lost"
    app = create_app(
        settings=RuntimeApiSettings(runtime_id="t", runtime_name="T", profile="real"),
        flight_data_monitor=flight_data_monitor(reader=reader),
        px4_state_provider=SimpleNamespace(state=lambda: lost.model_copy(deep=True),
                                           dangerous_command_rejection_reason=lambda: "PX4 MAVSDK connection lost"),
    )
    client = TestClient(app)
    app.state.flight_data.refresh()

    vehicle = client.get("/cli/vehicle/status").json()
    assert vehicle["freshness"] == "stale"  # still not a known, fresh state
    assert vehicle["degraded_reason"] == ("flight controller rebooting (planned, link dropped, waiting for PX4's "
                                          "heartbeat): PX4 MAVSDK connection lost")
    assert vehicle["latest"]["px4_reboot"]["state"] == "returning"

    reader.status["px4_reboot"] = _reboot("returning", elapsed=200.0)
    app.state.flight_data.refresh()
    vehicle = client.get("/cli/vehicle/status").json()
    assert vehicle["degraded_reason"].startswith("flight controller reboot overdue (200 s")

    reader.status["px4_reboot"] = _reboot("failed", active=False, seconds=150.0, error="no heartbeat")
    app.state.flight_data.refresh()
    vehicle = client.get("/cli/vehicle/status").json()
    assert vehicle["degraded_reason"] == "PX4 MAVSDK connection lost"
    assert "px4_reboot" not in vehicle["latest"]

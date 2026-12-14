from fastapi.testclient import TestClient

from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.logs import LogSource, LogSourceProvider


def test_fake_log_sources_list_tail_download_and_all_view(tmp_path):
    daemon_log = tmp_path / "daemon.log"
    runtime_log = tmp_path / "runtime.log"
    daemon_log.write_text("d1\nd2\nd3\n", encoding="utf-8")
    runtime_log.write_text("r1\nr2\n", encoding="utf-8")
    provider = LogSourceProvider(
        [
            LogSource("daemon", "Daemon", "file", daemon_log),
            LogSource("runtime_api", "Runtime API", "file", runtime_log),
        ]
    )

    assert [source.source_id for source in provider.list_sources()] == ["daemon", "runtime_api", "all"]
    assert provider.tail("daemon", lines=2) == [
        {"source_id": "daemon", "source_label": "Daemon", "kind": "file", "line": "d2"},
        {"source_id": "daemon", "source_label": "Daemon", "kind": "file", "line": "d3"},
    ]
    assert provider.tail("all", lines=3) == [
        {"source_id": "daemon", "source_label": "Daemon", "kind": "file", "line": "d3"},
        {"source_id": "runtime_api", "source_label": "Runtime API", "kind": "file", "line": "r1"},
        {"source_id": "runtime_api", "source_label": "Runtime API", "kind": "file", "line": "r2"},
    ]
    assert "[runtime_api] r2" in provider.download("all")


def test_runtime_api_log_rest_tail_and_download(tmp_path):
    daemon_log = tmp_path / "daemon.log"
    daemon_log.write_text("line1\nline2\n", encoding="utf-8")
    provider = LogSourceProvider([LogSource("daemon", "Daemon", "file", daemon_log)])
    client = TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="test-runtime",
                runtime_name="Test Runtime",
            ),
            log_provider=provider,
        )
    )
    token = client.post("/session/login", json={}).json()["session_token"]
    headers = {"Authorization": f"Bearer {token}"}

    sources = client.get("/logs/sources", headers=headers).json()["sources"]
    tail = client.get("/logs/daemon/tail?lines=1", headers=headers).json()["lines"]
    download = client.get("/logs/daemon/download", headers=headers).json()["content"]

    assert {source["source_id"] for source in sources} == {"daemon", "all"}
    assert tail == [{"source_id": "daemon", "source_label": "Daemon", "kind": "file", "line": "line2"}]
    assert "[daemon] line1" in download


def test_runtime_api_cli_log_tail_needs_no_cli_token(tmp_path):
    log_file = tmp_path / "daemon.log"
    log_file.write_text("line1\nline2\n", encoding="utf-8")
    client = TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="test-runtime",
                runtime_name="Test Runtime",
            ),
            log_provider=LogSourceProvider([LogSource("daemon", "Daemon", "file", log_file)]),
        )
    )

    response = client.get("/cli/logs/daemon/tail?lines=1")

    assert response.status_code == 200
    assert response.json()["lines"] == [
        {"source_id": "daemon", "source_label": "Daemon", "kind": "file", "line": "line2"}
    ]


def test_entity_directory_tail_prefers_current_run_log(tmp_path):
    stale = tmp_path / "older.log"
    current = tmp_path / "current.log"
    stale.write_text("stale\n", encoding="utf-8")
    current.write_text("one\ntwo\n", encoding="utf-8")

    rows = LogSourceProvider([]).tail_directory(
        "configuration_server", tmp_path, lines=1
    )

    assert rows == [
        {
            "source_id": "configuration_server",
            "source_label": "configuration_server",
            "kind": "entity",
            "line": "two",
        }
    ]


def test_appended_line_reader_reads_only_new_complete_lines(tmp_path):
    from iii_drone_runtime.api.logs import _AppendedLineReader

    log = tmp_path / "node.log"
    log.write_text("".join(f"line {index}\n" for index in range(10_000)), encoding="utf-8")
    reader = _AppendedLineReader(log)
    assert len(reader.read_new()) == 10_000
    assert reader.read_new() == []

    with log.open("a", encoding="utf-8") as handle:
        handle.write("tail 1\ntail 2\npart")
    # Only the appended bytes are read; the unfinished line waits for its newline.
    assert reader.read_new() == ["tail 1", "tail 2"]
    with log.open("a", encoding="utf-8") as handle:
        handle.write("ial\n")
    assert reader.read_new() == ["partial"]

    log.write_text("rotated\n", encoding="utf-8")  # truncated in place
    assert reader.read_new() == ["rotated"]
    replacement = tmp_path / "replacement.log"
    replacement.write_text("first after replace\n" * 3, encoding="utf-8")
    replacement.replace(log)  # new inode, larger than the old offset
    assert reader.read_new() == ["first after replace"] * 3


def test_tail_reads_backwards_from_the_end(tmp_path):
    from iii_drone_runtime.api.logs import _tail_lines

    log = tmp_path / "node.log"
    log.write_text("".join(f"line {index}\n" for index in range(50_000)), encoding="utf-8")
    assert _tail_lines(log, 3, block_bytes=64) == ["line 49997", "line 49998", "line 49999"]
    assert _tail_lines(log, 3) == ["line 49997", "line 49998", "line 49999"]
    short = tmp_path / "short.log"
    short.write_text("a\nb", encoding="utf-8")
    assert _tail_lines(short, 10) == ["a", "b"]
    assert _tail_lines(short, 0) == []


# -- the open flight's logs -------------------------------------------------------


def _flight(root, date, flight_id, entities=("mission_executor",)):
    """A flight folder ``<root>/<date>/<flight id>/`` with its ``logs/``."""
    from pathlib import Path

    flight = Path(root) / date / flight_id
    logs = flight / "logs"
    (logs / "journal").mkdir(parents=True)
    (logs / "journal" / "runtime_api.log").write_text("api 1\napi 2\n", encoding="utf-8")
    (logs / "journal" / "system_daemon.log").write_text("daemon 1\n", encoding="utf-8")
    (flight / "flight.yaml").write_text(f"id: {flight_id}\n", encoding="utf-8")
    for entity in entities:
        (logs / entity).mkdir(parents=True)
        (logs / entity / "output.log").write_text(f"{entity} output\n", encoding="utf-8")
    return flight


def test_the_newest_flight_is_found_by_date_and_start(tmp_path):
    from iii_drone_runtime.api.logs import newest_log_session

    assert newest_log_session(tmp_path / "missing") is None
    assert newest_log_session(tmp_path) is None
    _flight(tmp_path, "2026-11-30", "2026-11-30_23-59-00Z")
    _flight(tmp_path, "2026-12-01", "2026-12-01_08-00-00Z")
    _flight(tmp_path, "2026-12-01", "2026-12-01_14-15-02Z")
    # Two flights started in one second: the second is "_2".
    newest = _flight(tmp_path, "2026-12-01", "2026-12-01_14-15-02Z_2")
    (tmp_path / "2026-12-01" / "not-a-flight").mkdir()
    (tmp_path / "unknown").mkdir()
    session = newest_log_session(tmp_path)
    assert session.session_id == "2026-12-01_14-15-02Z_2"
    assert session.directory == newest / "logs"


def test_the_daemons_open_flight_wins_over_the_newest_folder(tmp_path):
    from iii_drone_runtime.api.logs import resolve_log_session

    reported = _flight(tmp_path, "2026-12-01", "2026-12-01_08-00-00Z")
    _flight(tmp_path, "2026-12-01", "2026-12-01_14-15-02Z")
    session = resolve_log_session(
        session_id="2026-12-01_08-00-00Z", session_dir=str(reported / "logs"), profile_root=tmp_path
    )
    assert session.directory == reported / "logs"
    assert session.session_id == "2026-12-01_08-00-00Z"
    # A reported folder that is not there falls back to the newest one.
    fallback = resolve_log_session(
        session_id="gone", session_dir=str(tmp_path / "gone"), profile_root=tmp_path
    )
    assert fallback.session_id == "2026-12-01_14-15-02Z"


def test_flight_sources_are_the_journals_and_each_nodes_output(tmp_path):
    from iii_drone_runtime.api.logs import LogSession

    flight = _flight(tmp_path, "2026-12-01", "2026-12-01_14-15-02Z", ("pose_relay", "mission_executor"))
    logs = flight / "logs"
    (logs / "configuration_server").mkdir()
    (logs / "configuration_server" / "current.log").write_text("cfg current\n", encoding="utf-8")
    (logs / "ros2_bag").mkdir()
    (logs / "ros2_bag" / "output.log").write_text("bag\n", encoding="utf-8")
    session = LogSession("2026-12-01_14-15-02Z", logs)
    provider = LogSourceProvider(session=lambda: session)
    sources = {source.source_id: source for source in provider.list_sources()}
    assert list(sources) == [
        "runtime_api",
        "daemon",
        "configuration_server",
        "mission_executor",
        "pose_relay",
        "ros2_bag",
        "all",
    ]
    assert sources["runtime_api"].path == logs / "journal" / "runtime_api.log"
    assert sources["daemon"].path == logs / "journal" / "system_daemon.log"
    assert sources["mission_executor"].path == logs / "mission_executor" / "output.log"
    # An older tree's current.log is still shown.
    assert sources["configuration_server"].path == logs / "configuration_server" / "current.log"
    assert [row["line"] for row in provider.tail("runtime_api", lines=1)] == ["api 2"]
    assert [row["line"] for row in provider.tail("pose_relay", lines=5)] == ["pose_relay output"]
    assert provider.session() == session


def test_without_a_flight_the_journals_are_listed_unreadable():
    provider = LogSourceProvider(session=lambda: None)
    assert [source.source_id for source in provider.list_sources()] == ["runtime_api", "daemon", "all"]
    assert "no readable file-backed log" in provider.tail("daemon", lines=1)[0]["line"]


def test_the_runtime_api_lists_the_open_flights_logs(tmp_path):
    from types import SimpleNamespace

    from iii_drone_runtime.api.system_adapter import RuntimeSystemStatus
    from flight_data_fakes import DaemonFlightData, daemon_flight_data, flight_data_monitor

    profile_root = tmp_path / "real"
    older = _flight(profile_root, "2026-12-01", "2026-12-01_08-00-00Z")
    newest = _flight(profile_root, "2026-12-01", "2026-12-01_14-15-02Z")

    class _System:
        daemon_client = SimpleNamespace()

        def status(self):
            return RuntimeSystemStatus("up", "active", "responding", True, True, iii_state="running")

        def log_dir(self, entity_id, *, session_dir=None):
            return str(session_dir / entity_id)

    # The daemon's open flight is the older folder (e.g. the newest was
    # written by another clock); its word wins once read.
    status = daemon_flight_data(root=str(tmp_path), profile="real")
    status["flight"] = {**status["flight"], "id": older.name, "dir": str(older)}
    reader = DaemonFlightData(status)
    app = create_app(
        settings=RuntimeApiSettings(
            runtime_id="test-runtime", runtime_name="Test Runtime", profile="real",
            flight_data_root=str(tmp_path),
        ),
        system_adapter=_System(),
        flight_data_monitor=flight_data_monitor(reader=reader, root=tmp_path),
    )
    client = TestClient(app)
    payload = client.get("/logs/sources").json()
    # Before the first look at the daemon, the newest flight of the profile.
    assert payload["session"] == {"session_id": newest.name, "directory": str(newest / "logs")}
    app.state.observe_iii_lifecycle()
    payload = client.get("/logs/sources").json()
    assert payload["session"] == {"session_id": older.name, "directory": str(older / "logs")}
    assert "mission_executor" in {source["source_id"] for source in payload["sources"]}
    tail = client.get("/logs/mission_executor/tail?lines=1").json()["lines"]
    assert tail[0]["line"] == "mission_executor output"
    assert client.get("/runtime/daemon/log-dir/mission_executor").json()["log_dir"] == str(
        older / "logs" / "mission_executor"
    )
    system = client.get("/system/health").json()
    assert system["log_session_id"] == older.name
    assert system["log_session_dir"] == str(older / "logs")


def test_the_flight_data_root_follows_supervisions_override(monkeypatch, tmp_path):
    monkeypatch.delenv("III_FLIGHT_DATA_ROOT", raising=False)
    assert RuntimeApiSettings.from_env().flight_data_root == "/home/iii/ws/flight-data"
    monkeypatch.setenv("III_FLIGHT_DATA_ROOT", str(tmp_path))
    assert RuntimeApiSettings.from_env().flight_data_root == str(tmp_path)

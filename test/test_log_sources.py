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


# -- the active III log session --------------------------------------------------


def _session(root, date, session_id, entities=("mission_executor",)):
    from pathlib import Path

    directory = Path(root) / date / session_id
    (directory / "journal").mkdir(parents=True)
    (directory / "journal" / "runtime_api.log").write_text("api 1\napi 2\n", encoding="utf-8")
    (directory / "journal" / "system_daemon.log").write_text("daemon 1\n", encoding="utf-8")
    (directory / "flights.txt").write_text("flight 1\n", encoding="utf-8")
    (directory / "session.yaml").write_text("session_id: x\n", encoding="utf-8")
    for entity in entities:
        (directory / entity / "ros").mkdir(parents=True)
        (directory / entity / "process.log").write_text(f"{entity} process\n", encoding="utf-8")
        (directory / entity / "current.log").write_text(f"{entity} current\n", encoding="utf-8")
    return directory


def test_the_newest_session_folder_is_found_by_date_and_start(tmp_path):
    from iii_drone_runtime.api.logs import newest_log_session

    assert newest_log_session(tmp_path / "missing") is None
    assert newest_log_session(tmp_path) is None
    _session(tmp_path, "2026-11-30", "2026-11-30_23-59-00Z")
    _session(tmp_path, "2026-12-01", "2026-12-01_08-00-00Z")
    _session(tmp_path, "2026-12-01", "2026-12-01_14-15-02Z")
    # Two sessions started in one second: the second is "_2".
    newest = _session(tmp_path, "2026-12-01", "2026-12-01_14-15-02Z_2")
    (tmp_path / "2026-12-01" / "not-a-session").mkdir()
    (tmp_path / "ground").mkdir()
    session = newest_log_session(tmp_path)
    assert session.session_id == "2026-12-01_14-15-02Z_2"
    assert session.directory == newest


def test_the_daemons_session_wins_over_the_newest_folder(tmp_path):
    from iii_drone_runtime.api.logs import resolve_log_session

    reported = _session(tmp_path, "2026-12-01", "2026-12-01_08-00-00Z")
    _session(tmp_path, "2026-12-01", "2026-12-01_14-15-02Z")
    session = resolve_log_session(
        session_id="2026-12-01_08-00-00Z", session_dir=str(reported), logs_root=tmp_path
    )
    assert session.directory == reported
    # A reported folder that is not there falls back to the newest one.
    fallback = resolve_log_session(
        session_id="gone", session_dir=str(tmp_path / "gone"), logs_root=tmp_path
    )
    assert fallback.session_id == "2026-12-01_14-15-02Z"


def test_session_sources_are_the_journals_flights_and_each_entity(tmp_path):
    from iii_drone_runtime.api.logs import LogSession

    directory = _session(tmp_path, "2026-12-01", "2026-12-01_14-15-02Z", ("pose_relay", "mission_executor"))
    (directory / "configuration_server").mkdir()
    (directory / "configuration_server" / "process.log").write_text("cfg process\n", encoding="utf-8")
    session = LogSession("2026-12-01_14-15-02Z", directory)
    provider = LogSourceProvider(session=lambda: session)
    sources = {source.source_id: source for source in provider.list_sources()}
    assert list(sources) == [
        "runtime_api",
        "daemon",
        "flights",
        "configuration_server",
        "mission_executor",
        "pose_relay",
        "all",
    ]
    assert sources["runtime_api"].path == directory / "journal" / "runtime_api.log"
    assert sources["daemon"].path == directory / "journal" / "system_daemon.log"
    assert sources["mission_executor"].path == directory / "mission_executor" / "current.log"
    # Without a current.log the entity's process log is shown.
    assert sources["configuration_server"].path == directory / "configuration_server" / "process.log"
    assert [row["line"] for row in provider.tail("runtime_api", lines=1)] == ["api 2"]
    assert [row["line"] for row in provider.tail("pose_relay", lines=5)] == ["pose_relay current"]
    assert provider.session() == session


def test_without_a_session_the_journals_are_listed_unreadable():
    provider = LogSourceProvider(session=lambda: None)
    assert [source.source_id for source in provider.list_sources()] == ["runtime_api", "daemon", "all"]
    assert "no readable file-backed log" in provider.tail("daemon", lines=1)[0]["line"]


def test_the_runtime_api_lists_the_active_sessions_logs(tmp_path):
    from types import SimpleNamespace

    from iii_drone_runtime.api.system_adapter import RuntimeSystemStatus

    logs_root = tmp_path / "real" / "logs"
    directory = _session(logs_root, "2026-12-01", "2026-12-01_14-15-02Z")

    class _System:
        daemon_client = SimpleNamespace()

        def status(self):
            return RuntimeSystemStatus(
                "up", "active", "responding", True, True,
                iii_state="running",
                log_session_id="2026-12-01_14-15-02Z",
                log_session_dir=str(directory),
            )

        def log_dir(self, entity_id, *, session_dir=None):
            return str(session_dir / entity_id)

    app = create_app(
        settings=RuntimeApiSettings(
            runtime_id="test-runtime", runtime_name="Test Runtime", profile="real",
            flight_data_root=str(tmp_path),
        ),
        system_adapter=_System(),
    )
    client = TestClient(app)
    payload = client.get("/logs/sources").json()
    # Before the first lifecycle look, the newest folder of the profile.
    assert payload["session"] == {"session_id": "2026-12-01_14-15-02Z", "directory": str(directory)}
    app.state.observe_iii_lifecycle()
    payload = client.get("/logs/sources").json()
    assert payload["session"]["session_id"] == "2026-12-01_14-15-02Z"
    assert "mission_executor" in {source["source_id"] for source in payload["sources"]}
    tail = client.get("/logs/mission_executor/tail?lines=1").json()["lines"]
    assert tail[0]["line"] == "mission_executor current"
    assert client.get("/runtime/daemon/log-dir/mission_executor").json()["log_dir"] == str(
        directory / "mission_executor"
    )
    system = client.get("/system/health").json()
    assert system["log_session_id"] == "2026-12-01_14-15-02Z"
    assert system["log_session_dir"] == str(directory)


def test_the_flight_data_root_follows_supervisions_override(monkeypatch, tmp_path):
    monkeypatch.delenv("III_FLIGHT_DATA_ROOT", raising=False)
    assert RuntimeApiSettings.from_env().flight_data_root == "/home/iii/ws/flight-data"
    monkeypatch.setenv("III_FLIGHT_DATA_ROOT", str(tmp_path))
    assert RuntimeApiSettings.from_env().flight_data_root == str(tmp_path)

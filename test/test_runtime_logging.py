"""The Runtime API's own logging (logging audit R1, R2, R5; L2): a configured
root handler at INFO with journal priorities, no uvicorn access log, and a
request log that leaves out GETs and the session heartbeat."""

from __future__ import annotations

import io
import logging
from types import SimpleNamespace

from iii_drone_runtime.api import main as main_module
from iii_drone_runtime.api.log_setup import (
    JournalFormatter,
    RequestLog,
    configure_logging,
    install_request_logging,
)


class _App:
    def __init__(self):
        self.middlewares = []
        # main() keeps the setup drift for /health here (docs: "Setup drift").
        self.state = SimpleNamespace()

    def middleware(self, kind):
        def register(function):
            self.middlewares.append((kind, function))
            return function

        return register


def test_main_configures_an_info_root_handler_and_disables_the_access_log(monkeypatch):
    calls = {}
    app = _App()

    class _Settings:
        host = "127.0.0.1"
        port = 8765

    monkeypatch.setattr(main_module.RuntimeApiSettings, "from_env", classmethod(lambda cls: _Settings()))
    monkeypatch.setattr(main_module, "create_app", lambda settings: app)
    monkeypatch.setattr(main_module.uvicorn, "run", lambda *args, **kwargs: calls.update(args=args, kwargs=kwargs))
    root = logging.getLogger()
    before = list(root.handlers), root.level
    try:
        assert main_module.main() == 0
        ours = [h for h in root.handlers if getattr(h, "_iii_runtime_handler", False)]
        assert len(ours) == 1
        assert root.level == logging.INFO
        assert calls["kwargs"]["access_log"] is False
        assert calls["kwargs"]["log_config"] is None
        assert calls["args"] == (app,)
        assert [kind for kind, _ in app.middlewares] == ["http"]
    finally:
        for handler in list(root.handlers):
            if handler not in before[0]:
                root.removeHandler(handler)
        root.setLevel(before[1])


def test_journal_lines_carry_the_syslog_priority_on_every_line():
    formatter = JournalFormatter(journal=True)
    try:
        raise RuntimeError("boom")
    except RuntimeError:
        record = logging.LogRecord("x.y", logging.ERROR, __file__, 1, "failed", (), None)
        import sys

        record.exc_info = sys.exc_info()
    lines = formatter.format(record).split("\n")
    assert lines[0] == "<3>ERROR [x.y] failed"
    assert all(line.startswith("<3>") for line in lines)
    warning = logging.LogRecord("x", logging.WARNING, __file__, 1, "w", (), None)
    info = logging.LogRecord("x", logging.INFO, __file__, 1, "i", (), None)
    debug = logging.LogRecord("x", logging.DEBUG, __file__, 1, "d", (), None)
    assert formatter.format(warning).startswith("<4>WARNING")
    assert formatter.format(info).startswith("<6>INFO")
    assert formatter.format(debug).startswith("<7>DEBUG")
    plain = JournalFormatter(journal=False).format(info)
    assert not plain.startswith("<") and plain.endswith("INFO [x] i")


def _propagating(monkeypatch, name):
    """ROS's launch logger class (loaded by the launch_testing pytest plugin)
    does not propagate; the Runtime API process never loads it."""
    logger = logging.getLogger(name)
    monkeypatch.setattr(logger, "propagate", True)
    return logger


def test_configure_logging_uses_the_journal_form_under_systemd(monkeypatch):
    _propagating(monkeypatch, "iii_drone_runtime.test")
    stream = io.StringIO()
    monkeypatch.setenv("JOURNAL_STREAM", "8:1234")
    root = logging.getLogger()
    level = root.level
    handler = configure_logging(logging.INFO, stream=stream)
    try:
        logging.getLogger("iii_drone_runtime.test").info("hello")
        logging.getLogger("iii_drone_runtime.test").debug("hidden")
        assert stream.getvalue() == "<6>INFO [iii_drone_runtime.test] hello\n"
    finally:
        root.removeHandler(handler)
        root.setLevel(level)


class _Clock:
    now = 0.0

    def __call__(self):
        return self.now


def test_request_log_skips_gets_and_the_heartbeat_and_bounds_their_failures(caplog, monkeypatch):
    _propagating(monkeypatch, "iii_drone_runtime.requests")
    caplog.set_level(logging.DEBUG, logger="iii_drone_runtime.requests")
    clock = _Clock()
    log = RequestLog(clock=clock)
    log.observe("POST", "/session/heartbeat", 200, 2.0, "10.0.0.2")
    log.observe("GET", "/state", 200, 1.0, "10.0.0.2")
    log.observe("POST", "/commands/actions/start", 200, 12.4, "10.0.0.2")
    log.observe("POST", "/commands/actions/start", 409, 3.0, "10.0.0.2")
    for _ in range(3):
        log.observe("GET", "/state", 503, 1.0, "10.0.0.2")
    clock.now = 31.0
    log.observe("GET", "/state", 503, 1.0, "10.0.0.2")
    messages = [(r.levelname, r.getMessage()) for r in caplog.records]
    assert messages == [
        ("INFO", "POST /commands/actions/start 200 12 ms from 10.0.0.2"),
        ("WARNING", "POST /commands/actions/start 409 3 ms from 10.0.0.2"),
        ("WARNING", "GET /state 503 1 ms from 10.0.0.2"),
        ("WARNING", "GET /state 503 1 ms from 10.0.0.2"),
    ]


def test_the_request_log_middleware_logs_through_fastapi(caplog, monkeypatch):
    _propagating(monkeypatch, "iii_drone_runtime.requests")
    from fastapi import FastAPI
    from fastapi.testclient import TestClient

    app = FastAPI()

    @app.post("/session/heartbeat")
    def heartbeat():
        return {}

    @app.post("/commands/x")
    def command():
        return {}

    install_request_logging(app)
    caplog.set_level(logging.INFO, logger="iii_drone_runtime.requests")
    client = TestClient(app)
    client.post("/session/heartbeat")
    client.post("/commands/x")
    messages = [r.getMessage() for r in caplog.records if r.name == "iii_drone_runtime.requests"]
    assert len(messages) == 1 and messages[0].startswith("POST /commands/x 200 ")

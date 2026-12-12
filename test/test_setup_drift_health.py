"""The Runtime API reports whether it still runs the setup and code a restart would give it (docs: "Setup drift")."""

from types import SimpleNamespace

from fastapi.testclient import TestClient

from iii_drone_runtime.api import main as api_main
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app


def _app():
    return create_app(RuntimeApiSettings(runtime_id="test-runtime", runtime_name="Test Runtime", profile="sim"))


def test_health_carries_the_setup_drift_main_takes():
    app = _app()
    app.state.setup_drift = lambda: {"state": "changed", "changed": ["setup/setup_dev.bash"]}
    body = TestClient(app).get("/health").json()
    assert body == {"api": "up", "setup_drift": {"state": "changed", "changed": ["setup/setup_dev.bash"]}}


def test_health_without_a_fingerprint_is_just_up():
    assert TestClient(_app()).get("/health").json() == {"api": "up"}


def test_main_fingerprints_the_setup_before_the_app_and_serves_it(monkeypatch, tmp_path):
    monkeypatch.setenv("WORKSPACE_DIR", str(tmp_path))
    (tmp_path / "setup").mkdir()
    script = tmp_path / "setup" / "setup_dev.bash"
    script.write_text("export III_SYSTEM_PROFILE=sim\n")
    served = {}

    def create(settings):
        # A setup change while the app is built is a change after the start.
        script.write_text("export III_SYSTEM_PROFILE=sim  # changed during start-up\n")
        return _app()

    monkeypatch.setattr(api_main, "configure_logging", lambda level: None)
    monkeypatch.setattr(api_main, "create_app", create)
    monkeypatch.setattr(api_main.RuntimeApiSettings, "from_env",
                        classmethod(lambda cls: SimpleNamespace(host="127.0.0.1", port=0)))
    monkeypatch.setattr(api_main.uvicorn, "run", lambda app, **kwargs: served.setdefault("app", app))
    assert api_main.main() == 0
    body = TestClient(served["app"]).get("/health").json()
    assert body["setup_drift"]["state"] == "changed"
    assert body["setup_drift"]["changed"] == ["setup/setup_dev.bash"]

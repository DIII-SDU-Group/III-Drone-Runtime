"""The Runtime API reports whether it still runs the setup and code a restart would give it (docs: "Setup drift")."""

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


def test_main_fingerprints_this_process(monkeypatch, tmp_path):
    monkeypatch.setenv("WORKSPACE_DIR", str(tmp_path))
    (tmp_path / "setup").mkdir()
    script = tmp_path / "setup" / "setup_dev.bash"
    script.write_text("export III_SYSTEM_PROFILE=sim\n")
    setup_drift = api_main._setup_drift()
    assert setup_drift()["state"] == "current"
    script.write_text("export III_SYSTEM_PROFILE=sim  # changed\n")
    assert setup_drift()["changed"] == ["setup/setup_dev.bash"]

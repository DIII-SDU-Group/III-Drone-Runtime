import logging
from fastapi.testclient import TestClient
from iii_drone_contracts import API_VERSION

from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.mdns import (
    RuntimeApiAdvertiser,
    runtime_api_advertisement_properties,
)


def test_runtime_api_settings_reads_complete_environment(monkeypatch):
    monkeypatch.setenv("III_RUNTIME_API_ID", "runtime-1")
    monkeypatch.setenv("III_RUNTIME_API_NAME", "Runtime One")
    monkeypatch.setenv("III_RUNTIME_API_PROFILE", "sim")
    monkeypatch.setenv("III_RUNTIME_API_HOST", "127.0.0.1")
    monkeypatch.setenv("III_RUNTIME_API_PORT", "9876")
    monkeypatch.setenv("III_RUNTIME_API_MDNS_ENABLED", "1")
    monkeypatch.setenv("III_RUNTIME_API_MDNS_INSTANCE", "Runtime One API")
    monkeypatch.setenv("III_RUNTIME_API_MDNS_HOST", "runtime-one.local")
    monkeypatch.setenv("III_RUNTIME_API_SYSTEM_ID", "drone-1")
    monkeypatch.setenv("III_RUNTIME_API_HEARTBEAT_INTERVAL_SEC", "3")
    monkeypatch.setenv("III_RUNTIME_API_SESSION_LEASE_TIMEOUT_SEC", "11")
    monkeypatch.setenv("III_PX4_LINK_GRPC_PORT", "50061")
    monkeypatch.setenv("III_RUNTIME_API_PX4_SYSTEM_ID", "8")
    monkeypatch.setenv("III_RUNTIME_API_PX4_ENABLED", "0")
    monkeypatch.setenv("III_RUNTIME_API_LOG_DIR", "/var/log/iii-runtime-api")

    settings = RuntimeApiSettings.from_env()

    assert settings.runtime_id == "runtime-1"
    assert settings.runtime_name == "Runtime One"
    assert settings.profile == "sim"
    assert settings.host == "127.0.0.1"
    assert settings.port == 9876
    assert settings.mdns_enabled is True
    assert settings.mdns_instance_name == "Runtime One API"
    assert settings.mdns_advertise_host == "runtime-one.local"
    assert settings.system_id == "drone-1"
    assert settings.heartbeat_interval_seconds == 3
    assert settings.lease_timeout_seconds == 11
    # A client of the PX4 link (iii-px4-link.service), never its own server.
    assert settings.px4_link_endpoint == "127.0.0.1:50061"
    assert settings.px4_system_id == 8
    assert settings.px4_command_transport_enabled is False
    assert settings.log_dir == "/var/log/iii-runtime-api"


def test_hil_profile_uses_ordinary_identity_and_immediate_onboard_logs(monkeypatch):
    monkeypatch.setenv("III_RUNTIME_API_PROFILE", "hil")
    monkeypatch.setenv("III_RUNTIME_API_ID", "iii-aircraft-runtime")
    monkeypatch.setenv("III_RUNTIME_API_SYSTEM_ID", "iii-aircraft")

    settings = RuntimeApiSettings.from_env()

    assert settings.profile == "hil"
    assert settings.session_log_root is None


def test_real_profile_accepts_default_identity(monkeypatch):
    monkeypatch.setenv("III_RUNTIME_API_PROFILE", "real")

    settings = RuntimeApiSettings.from_env()

    assert settings.profile == "real"
    assert settings.runtime_id == "iii-runtime"
    assert settings.system_id == "iii-drone"


def test_runtime_api_accepts_browser_and_cli_requests_without_credentials():
    app = create_app(settings=RuntimeApiSettings(profile="real"))
    client = TestClient(app)

    assert client.get("/session").status_code == 200
    assert client.get("/cli/readiness").status_code == 200


def test_login_needs_no_password_and_accepts_older_clients_that_send_one():
    client = TestClient(create_app(settings=RuntimeApiSettings(profile="real")))

    login = client.post("/session/login", json={})
    older_client = client.post(
        "/session/login", json={"password": "anything", "client_label": "older-gui"}
    )

    assert login.status_code == 200
    assert login.json()["session_token"] == "developer-access"
    assert older_client.status_code == 200


def test_identity_exposes_configured_system_id():
    app = create_app(
        settings=RuntimeApiSettings(
            runtime_id="runtime-1",
            runtime_name="Runtime One",
            profile="sim",
            system_id="drone-1",
        )
    )

    response = TestClient(app).get("/identity")

    assert response.json()["host_label"] == "drone-1"


class _FakeAdvertiser:
    def __init__(self):
        self.started = False
        self.stopped = False

    def start(self) -> None:
        self.started = True

    def stop(self) -> None:
        self.stopped = True


def test_mdns_advertisement_starts_and_stops_with_app_lifecycle():
    advertiser = _FakeAdvertiser()
    app = create_app(
        settings=RuntimeApiSettings(
            runtime_id="runtime-1",
            runtime_name="Runtime One",
            profile="sim",
            system_id="drone-1",
        ),
        mdns_advertiser=advertiser,
    )

    with TestClient(app):
        assert advertiser.started is True
        assert advertiser.stopped is False

    assert advertiser.stopped is True


class _FakeServiceInfo:
    def __init__(self, service_type, name, *, addresses, port, properties, server):
        self.service_type = service_type
        self.name = name
        self.addresses = addresses
        self.port = port
        self.properties = properties
        self.server = server


class _FakeZeroconf:
    def __init__(self):
        self.registered = None
        self.unregistered = None
        self.closed = False

    def register_service(self, service_info, allow_name_change=False) -> None:
        self.allow_name_change = allow_name_change
        self.registered = service_info

    def unregister_service(self, service_info) -> None:
        self.unregistered = service_info

    def close(self) -> None:
        self.closed = True


def test_runtime_api_advertiser_registers_expected_mdns_metadata():
    zeroconf = _FakeZeroconf()
    advertiser = RuntimeApiAdvertiser(
        runtime_id="runtime-1",
        runtime_name="Runtime One",
        profile="sim",
        bind_host="0.0.0.0",
        port=8765,
        instance_name="Runtime One API",
        system_id="drone-1",
        zeroconf_factory=lambda: zeroconf,
        service_info_factory=_FakeServiceInfo,
        host_resolver=lambda bind_host, advertise_host: "192.168.1.10",
        server_name_resolver=lambda: "runtime-one.local.",
    )

    advertiser.start()

    assert zeroconf.registered is not None
    assert zeroconf.registered.service_type == "_iii-runtime-api._tcp.local."
    assert zeroconf.registered.name == "Runtime One API._iii-runtime-api._tcp.local."
    assert zeroconf.registered.port == 8765
    assert zeroconf.registered.server == "runtime-one.local."
    assert zeroconf.registered.properties == {
        "runtime_id": "runtime-1",
        "runtime_name": "Runtime One",
        "name": "Runtime One",
        "system_id": "drone-1",
        "host": "192.168.1.10",
        "port": "8765",
        "api_version": API_VERSION,
        "scheme": "http",
        "profile": "sim",
    }

    advertiser.stop()

    assert zeroconf.unregistered is zeroconf.registered
    assert zeroconf.closed is True


def test_wildcard_mdns_advertisement_never_publishes_hostname_loopback(monkeypatch):
    from iii_drone_runtime.api import mdns

    class _RouteProbe:
        def connect(self, target):
            assert target == ("192.0.2.1", 9)

        def getsockname(self):
            return ("10.42.0.15", 43123)

        def close(self):
            pass

    monkeypatch.setattr(mdns.socket, "socket", lambda *_args: _RouteProbe())
    monkeypatch.setattr(mdns.socket, "gethostname", lambda: "iii")
    monkeypatch.setattr(mdns.socket, "gethostbyname", lambda _name: "127.0.1.1")

    assert mdns._default_advertise_host("0.0.0.0", None) == "10.42.0.15"


def test_identity_matches_advertised_metadata_and_does_not_expose_operational_state():
    settings = RuntimeApiSettings(
        runtime_id="runtime-1",
        runtime_name="Runtime One",
        profile="sim",
        system_id="drone-1",
        host="127.0.0.1",
        port=8765,
    )
    app = create_app(settings=settings)
    identity_response = TestClient(app).get("/identity")
    properties = runtime_api_advertisement_properties(
        runtime_id=settings.runtime_id,
        runtime_name=settings.runtime_name,
        profile=settings.profile,
        system_id=settings.system_id,
        host=settings.host,
        port=settings.port,
    )

    identity = identity_response.json()
    assert identity["runtime_id"] == properties["runtime_id"]
    assert identity["runtime_name"] == properties["runtime_name"]
    assert identity["profile"] == properties["profile"]
    assert identity["host_label"] == properties["system_id"]
    assert identity["compatibility"]["api_version"] == properties["api_version"]
    assert "system" not in identity
    assert "vehicle" not in identity
    assert TestClient(app).get("/runtime/status").status_code == 200


class _ClashingZeroconf(_FakeZeroconf):
    """Another runtime holds the name: zeroconf renames with allow_name_change, else raises."""

    def register_service(self, service_info, allow_name_change=False) -> None:
        if not allow_name_change:
            raise RuntimeError("NonUniqueNameException")
        service_info.name = service_info.name.replace("Runtime One.", "Runtime One-2.", 1)
        self.registered = service_info


class _FailingZeroconf(_FakeZeroconf):
    def register_service(self, service_info, allow_name_change=False) -> None:
        raise OSError("no multicast route")


def _advertiser(zeroconf):
    return RuntimeApiAdvertiser(
        runtime_id="runtime-1",
        runtime_name="Runtime One",
        profile="sim",
        bind_host="10.0.0.2",
        port=8765,
        instance_name="Runtime One",
        system_id="drone-1",
        zeroconf_factory=lambda: zeroconf,
        service_info_factory=_FakeServiceInfo,
        server_name_resolver=lambda: "drone-1.local.",
    )


def test_a_taken_mdns_name_is_renamed_not_fatal(caplog, monkeypatch):
    """Two runtimes with one instance name on a LAN: the second crash-looped at startup."""
    # ROS's launch logger class (launch_testing plugin) does not propagate.
    monkeypatch.setattr(logging.getLogger("iii_drone_runtime.mdns"), "propagate", True)
    caplog.set_level("INFO", logger="iii_drone_runtime.mdns")
    zeroconf = _ClashingZeroconf()
    advertiser = _advertiser(zeroconf)
    advertiser.start()
    assert zeroconf.registered.name.startswith("Runtime One-2.")
    assert any("is taken on this network; advertised as Runtime One-2." in r.getMessage() for r in caplog.records)
    advertiser.stop()
    assert zeroconf.unregistered is zeroconf.registered and zeroconf.closed


def test_a_failed_mdns_registration_leaves_the_api_running(caplog, monkeypatch):
    # ROS's launch logger class (launch_testing plugin) does not propagate.
    monkeypatch.setattr(logging.getLogger("iii_drone_runtime.mdns"), "propagate", True)
    caplog.set_level("INFO", logger="iii_drone_runtime.mdns")
    zeroconf = _FailingZeroconf()
    advertiser = _advertiser(zeroconf)
    advertiser.start()  # no exception: the API starts without the advertisement
    assert zeroconf.closed is True
    assert [r.levelname for r in caplog.records] == ["WARNING"]
    advertiser.stop()  # nothing to unregister

import json
from types import SimpleNamespace

import pytest

from fastapi.testclient import TestClient

from iii_drone_contracts import (
    ConfigurationManifest,
    ConfigurationStatus,
    VehicleDomainState,
)
from iii_drone_contracts.envelopes import Freshness, SourceAvailability

from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api.runtime_commands import (
    RUNTIME_MUTATING_COMMANDS,
    RUNTIME_READ_ONLY_COMMANDS,
    runtime_command_permission,
)
from iii_drone_runtime.api.safety import RuntimeMutationGate, VehicleSafetyState
from iii_drone_runtime.api.system_adapter import RuntimeSystemAdapter

from arming_fakes import arming_holds as fake_arming_holds
from flight_data_fakes import blocking_px4_log, daemon_flight_data


class _FakeDaemonClient:
    def __init__(self):
        self.calls = []

    def ping(self):
        return True

    def status(self):
        self.calls.append(("status",))
        return {
            "booted": True,
            "active": True,
            "managed_nodes": {"node-a": "active"},
            "services": {"service-a": {"ready": True, "reason": "ready"}},
        }

    def runtime_status(self):
        self.calls.append(("runtime_status",))
        return {
            "booted": True,
            "active": True,
            "managed_nodes": {"node-a": "active"},
            "services": {"service-a": {"ready": True, "reason": "ready"}},
        }

    def boot(self, profile):
        self.calls.append(("boot", profile))
        return {"success": True, "profile": profile}

    def start(self, **kwargs):
        self.calls.append(("start", kwargs))
        return {"success": True}

    def stop(self, **kwargs):
        self.calls.append(("stop", kwargs))
        return {"success": True}

    def restart(self, **kwargs):
        self.calls.append(("restart", kwargs))
        return {"success": True}

    def shutdown(self, **kwargs):
        self.calls.append(("shutdown", kwargs))
        return {"success": True}

    def list_nodes(self):
        self.calls.append(("list_nodes",))
        return ["node-a"]

    def list_services(self):
        self.calls.append(("list_services",))
        return ["service-a"]

    def service_start(self, service_id):
        self.calls.append(("service_start", service_id))
        return {"success": True, "service_id": service_id}

    def service_stop(self, service_id):
        self.calls.append(("service_stop", service_id))
        return {"success": True, "service_id": service_id}

    def service_restart(self, service_id):
        self.calls.append(("service_restart", service_id))
        return {"success": True, "service_id": service_id}

    def lifecycle_check(self, operation, force=False, **fields):
        self.calls.append(("lifecycle_check", operation, force))
        return {"allowed": True, "refusals": [], "forced": []}


class _FakeSystemd:
    def is_active(self, service):
        del service
        return True

    def start(self, service):
        del service

    def restart(self, service):
        del service


def _client(
    daemon: _FakeDaemonClient, mutation_gate=None, configuration_adapter=None, arming_holds=None
) -> TestClient:
    adapter = RuntimeSystemAdapter(daemon_client=daemon, systemd=_FakeSystemd())
    vehicle = VehicleDomainState(
        freshness=Freshness.FRESH,
        source_availability=SourceAvailability.AVAILABLE,
        armed=False,
        in_air=False,
        nav_state="hold",
    )
    return TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="test-runtime",
                runtime_name="Test Runtime",
            ),
            system_adapter=adapter,
            configuration_adapter=configuration_adapter,
            px4_state_provider=SimpleNamespace(
                state=lambda: vehicle,
                dangerous_command_rejection_reason=lambda: None,
            ),
            arming_holds=arming_holds if arming_holds is not None else fake_arming_holds(),
            mutation_gate=(
                mutation_gate
                if mutation_gate is not None
                else RuntimeMutationGate(
                    VehicleSafetyState(
                        known=True, fresh=True, armed=False, in_air=False
                    )
                )
            ),
        )
    )


def _client_without_runtime_mutation_gate(daemon: _FakeDaemonClient) -> TestClient:
    adapter = RuntimeSystemAdapter(daemon_client=daemon, systemd=_FakeSystemd())
    return TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="test-runtime",
                runtime_name="Test Runtime",
            ),
            system_adapter=adapter,
        )
    )


def _headers(client: TestClient) -> dict[str, str]:
    token = client.post("/session/login", json={}).json()[
        "session_token"
    ]
    return {"Authorization": f"Bearer {token}"}


def test_runtime_command_classification_sets_are_explicit():
    assert "runtime.status" in RUNTIME_READ_ONLY_COMMANDS
    assert "runtime.list_entities" in RUNTIME_READ_ONLY_COMMANDS
    assert "runtime.stop" in RUNTIME_MUTATING_COMMANDS
    assert "runtime.service.restart" in RUNTIME_MUTATING_COMMANDS
    assert runtime_command_permission("runtime.status") == "read_only"
    assert runtime_command_permission("runtime.stop") == "mutating"


def test_runtime_status_and_list_commands_use_daemon_and_serialize_results():
    daemon = _FakeDaemonClient()
    client = _client(daemon)
    headers = _headers(client)

    status = client.post(
        "/commands/actions/start",
        headers=headers,
        json={"request_id": "r-1", "command_id": "runtime.status"},
    ).json()
    nodes = client.post(
        "/commands/actions/start",
        headers=headers,
        json={"request_id": "r-2", "command_id": "runtime.list_entities"},
    ).json()

    assert status["accepted"] is True
    assert status["result"]["permission"] == "read_only"
    assert status["result"]["daemon"]["booted"] is True
    assert nodes["result"]["daemon"]["managed_nodes"] == {"node-a": "active"}

    services = client.post(
        "/commands/actions/start",
        headers=headers,
        json={"request_id": "r-3", "command_id": "runtime.list_services"},
    ).json()
    assert services["result"]["daemon"]["services"] == {
        "service-a": {"ready": True, "reason": "ready"}
    }
    assert daemon.calls.count(("runtime_status",)) == 3
    assert ("status",) not in daemon.calls


def test_runtime_mutating_commands_use_daemon_and_emit_event_entries():
    daemon = _FakeDaemonClient()
    client = _client(daemon)
    headers = _headers(client)

    response = client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": "r-3",
            "command_id": "runtime.service.restart",
            "client_label": "pytest",
            "parameters": {"service_id": "micro_ros_agent"},
        },
    ).json()

    assert response["accepted"] is True
    assert ("service_restart", "micro_ros_agent") in daemon.calls

    events = client.get("/events/recent", headers=headers).json()
    categories = [event["category"] for event in events]
    assert "command_request" in categories
    assert "command_decision" in categories
    assert events[-1]["command_id"] == "runtime.service.restart"


def test_runtime_mutating_commands_are_not_vehicle_gated_by_default():
    daemon = _FakeDaemonClient()
    client = _client_without_runtime_mutation_gate(daemon)
    headers = _headers(client)

    response = client.post(
        "/commands/actions/start",
        headers=headers,
        json={"request_id": "r-default-gate", "command_id": "runtime.shutdown"},
    ).json()

    assert response["accepted"] is True
    # The daemon's operation is named after the request (lifecycle progress).
    assert (
        "shutdown",
        {"select_nodes": [], "include_dependencies": False, "operation_id": "r-default-gate",
         "source": "runtime-api"},
    ) in daemon.calls


def test_runtime_command_errors_are_serialized_as_rejected_results():
    class _FailingDaemon(_FakeDaemonClient):
        def stop(self, **kwargs):
            del kwargs
            raise RuntimeError("daemon unavailable")

    client = _client(_FailingDaemon())
    headers = _headers(client)

    response = client.post(
        "/commands/actions/start",
        headers=headers,
        json={"request_id": "r-4", "command_id": "runtime.stop"},
    ).json()

    assert response["accepted"] is False
    assert response["message"] == "daemon unavailable"


def test_runtime_command_daemon_failure_is_not_reported_as_accepted():
    class _RejectedStartDaemon(_FakeDaemonClient):
        def start(self, **kwargs):
            self.calls.append(("start", kwargs))
            return {
                "success": False,
                "error": "configuration_server did not reach ACTIVE",
                "managed_nodes": [],
            }

    client = _client(_RejectedStartDaemon())
    headers = _headers(client)

    response = client.post(
        "/commands/actions/start",
        headers=headers,
        json={"request_id": "r-daemon-failed", "command_id": "runtime.start"},
    ).json()

    assert response["accepted"] is False
    assert response["started"] is False
    assert response["message"] == "configuration_server did not reach ACTIVE"
    assert response["result"]["daemon"]["success"] is False


def test_system_start_runs_canonical_boot_start_and_reports_readiness_stages():
    class _ColdDaemon(_FakeDaemonClient):
        def __init__(self):
            super().__init__()
            self.booted = False
            self.active = False

        def status(self):
            self.calls.append(("status",))
            return {
                "booted": self.booted,
                "active": self.active,
                "profile": "real" if self.booted else None,
                "managed_nodes": {"mission_executor": "active"} if self.active else {},
                "services": {"micro_ros_agent": {"ready": self.active}},
            }

        def boot(self, profile):
            self.calls.append(("boot", profile))
            self.booted = True
            return {"booted": True, "profile": profile}

        def start(self, **kwargs):
            self.calls.append(("start", kwargs))
            self.active = True
            return {"success": True}

    daemon = _ColdDaemon()
    client = _client(daemon)
    headers = _headers(client)

    response = client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": "system-start",
            "command_id": "runtime.system_start",
            "parameters": {"profile": "real"},
        },
    ).json()

    assert response["accepted"] is True
    result = response["result"]["daemon"]
    assert result["ready"] is True
    assert [stage["stage"] for stage in result["stages"]] == [
        "status",
        "boot",
        "start",
        "readiness",
    ]
    assert result["stages"][-1]["status"] == "complete"
    assert ("boot", "real") in daemon.calls
    start = next(call for call in daemon.calls if call[0] == "start")
    assert _without_progress(start[1]) == {"activate": True, "select_nodes": [], "include_dependencies": False}
    # Boot and start are their own lifecycle operations, named after the request.
    assert start[1]["operation_id"].endswith("-start")
    progress = [
        event
        for event in client.get("/events/recent", headers=headers).json()
        if event["category"] == "command_progress"
    ]
    assert [event["details"]["stage"] for event in progress] == [
        "status",
        "boot",
        "start",
        "readiness",
    ]


@pytest.mark.parametrize("command_id", ["runtime.start", "runtime.system_start"])
def test_a_stack_start_never_confirms_pending_boot_values_nor_stops_the_stack(command_id):
    # A constant applied while III runs stays pending: a start keeps every
    # node's process, which still holds the value it booted with. Only the
    # cold restart of III confirms it; the start must not try, fail and stop
    # the stack again.
    class _ConfigurationAdapter:
        def manifest(self):
            return ConfigurationManifest(
                status=ConfigurationStatus(
                    configuration_server_available=True,
                    pending_restart=True,
                    pending_constant_names=["/control/immutable_name"],
                    pending_boot_values={"/control/immutable_name": "beta"},
                )
            )

        def activate_pending_boot_parameters(self):
            raise AssertionError("a start must not confirm pending boot values")

    class _StoppedDaemon(_FakeDaemonClient):
        """Booted with the stack stopped until a start."""

        def status(self):
            self.calls.append(("status",))
            started = any(call[0] == "start" for call in self.calls)
            return {
                "booted": True,
                "active": started,
                "managed_nodes": {"node-a": "active" if started else "unconfigured"},
                "services": {},
            }

    daemon = _StoppedDaemon()
    client = _client(daemon, configuration_adapter=_ConfigurationAdapter())
    headers = _headers(client)

    response = client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": f"start-with-pending-{command_id}",
            "command_id": command_id,
            "parameters": {"activate": True, "select_nodes": [], "include_dependencies": False},
        },
    ).json()

    assert response["accepted"] is True, response
    start = next(call for call in daemon.calls if call[0] == "start")
    assert _without_progress(start[1]) == {"activate": True, "select_nodes": [], "include_dependencies": False}
    assert not any(call[0] == "stop" for call in daemon.calls)
    assert "configuration_boot_confirmation" not in json.dumps(response)


def test_partial_start_never_confirms_pending_boot():
    class _ConfigurationAdapter:
        def manifest(self):
            raise AssertionError("partial starts must not inspect pending boot state")

        def activate_pending_boot_parameters(self):
            raise AssertionError("partial starts must not confirm pending boot state")

    daemon = _FakeDaemonClient()
    client = _client(daemon, configuration_adapter=_ConfigurationAdapter())
    headers = _headers(client)

    response = client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": "partial-start",
            "command_id": "runtime.start",
            "parameters": {"activate": True, "select_nodes": ["mission_executor"]},
        },
    ).json()

    assert response["accepted"] is True


class _PendingConfigurationAdapter:
    def __init__(self, daemon):
        self.pending = True
        self.daemon = daemon

    def activate_pending_boot_parameters(self):
        # Confirmed only from the graph the cold restart booted.
        assert any(call[0] == "restart" for call in self.daemon.calls)
        self.pending = False
        return {
            "success": True,
            "activated_parameter_names": ["/control/immutable_name"],
        }

    def manifest(self):
        return ConfigurationManifest(
            status=ConfigurationStatus(
                configuration_server_available=True,
                pending_restart=self.pending,
            )
        )


def _parameter_cold_restart(client):
    return client.post(
        "/commands/actions/start",
        headers=_headers(client),
        json={
            "request_id": "parameter-cold-restart",
            "command_id": "runtime.parameter_cold_restart",
        },
    ).json()


def test_parameter_cold_restart_restarts_iii_cold_and_confirms_the_pending_values():
    # Boot-only values are read only when a process starts, from the active
    # set resolved at the boot: a cold full restart (shutdown and boot, the
    # flight continuing, then a start), not a lifecycle stop/start.
    daemon = _FakeDaemonClient()
    client = _client(daemon, configuration_adapter=_PendingConfigurationAdapter(daemon))

    response = _parameter_cold_restart(client)

    assert response["accepted"] is True
    assert ("restart", {"cold": True, "select_nodes": [], "include_dependencies": False}) in daemon.calls
    assert not any(call[0] in {"stop", "start", "shutdown", "boot"} for call in daemon.calls)
    result = response["result"]["daemon"]
    assert result["activation"]["activated_parameter_names"] == ["/control/immutable_name"]
    assert result["confirmed_pending_restart"] is False


def test_parameter_cold_restart_stops_the_stack_when_the_values_are_not_confirmed():
    class _Unconfirmed(_PendingConfigurationAdapter):
        def activate_pending_boot_parameters(self):
            raise RuntimeError("fresh runtime readback does not match pending boot values")

    daemon = _FakeDaemonClient()
    client = _client(daemon, configuration_adapter=_Unconfirmed(daemon))

    response = _parameter_cold_restart(client)

    assert response["accepted"] is False
    assert "readback does not match" in response["message"]
    assert ("stop", {"cleanup": True, "select_nodes": [], "include_dependencies": False}) in daemon.calls


def test_parameter_cold_restart_reports_a_failed_restart():
    class _FailingRestart(_FakeDaemonClient):
        def restart(self, **kwargs):
            self.calls.append(("restart", kwargs))
            return {"success": False, "error": "System boot failed during cold full restart."}

    daemon = _FailingRestart()
    client = _client(daemon, configuration_adapter=_PendingConfigurationAdapter(daemon))

    response = _parameter_cold_restart(client)

    assert response["accepted"] is False
    assert "System boot failed" in response["message"]


def test_parameter_cold_restart_holds_arming_across_the_restart_and_the_activation():
    """L8: one operation hold from before the cold restart until the activation is written."""
    holds = fake_arming_holds()
    seen = {}

    class _Daemon(_FakeDaemonClient):
        def restart(self, **kwargs):
            seen["restart"] = dict(holds.wanted())
            return super().restart(**kwargs)

    class _Adapter(_PendingConfigurationAdapter):
        def activate_pending_boot_parameters(self):
            seen["activation"] = dict(holds.wanted())
            return super().activate_pending_boot_parameters()

    daemon = _Daemon()
    client = _client(daemon, configuration_adapter=_Adapter(daemon), arming_holds=holds)

    response = _parameter_cold_restart(client)

    assert response["accepted"] is True, response
    assert seen["restart"]["runtime_api/parameter_cold_restart/1"] == "parameter cold restart running"
    assert seen["activation"]["runtime_api/parameter_cold_restart/1"] == "parameter cold restart running"
    assert "runtime_api/parameter_cold_restart/1" not in holds.wanted()
    sent = [request[:2] for request in holds.fake_client.requests if "parameter_cold_restart" in request[1]]
    assert sent == [(0, "runtime_api/parameter_cold_restart/1"), (1, "runtime_api/parameter_cold_restart/1")]


def test_parameter_cold_restart_changes_nothing_without_a_reachable_authority():
    daemon = _FakeDaemonClient()
    client = _client(
        daemon,
        configuration_adapter=_PendingConfigurationAdapter(daemon),
        arming_holds=fake_arming_holds(reachable=False),
    )

    response = _parameter_cold_restart(client)

    assert response["accepted"] is False
    assert response["message"].startswith("arming cannot be held for parameter cold restart running")
    assert not any(call[0] == "restart" for call in daemon.calls)


# -- D1: the daemon decides the in-flight refusal; this API passes force ----------


@pytest.mark.parametrize(
    ("command_id", "parameters", "call"),
    [
        ("runtime.stop", {"cleanup": True}, "stop"),
        ("runtime.restart", {"cold": True}, "restart"),
        ("runtime.shutdown", {}, "shutdown"),
    ],
)
def test_force_is_passed_to_the_daemon_only_when_set(command_id, parameters, call):
    daemon = _FakeDaemonClient()
    client = _client(daemon)
    headers = _headers(client)
    for request_id, extra in (("plain", {}), ("forced", {"force": True})):
        response = client.post(
            "/commands/actions/start",
            headers=headers,
            json={"request_id": f"{call}-{request_id}", "command_id": command_id,
                  "parameters": {**parameters, **extra}},
        ).json()
        assert response["accepted"] is True, response
    calls = [entry[1] for entry in daemon.calls if entry[0] == call]
    assert "force" not in calls[0]
    assert calls[1]["force"] is True


def test_force_reaches_a_service_stop_and_restart():
    class _Daemon(_FakeDaemonClient):
        def service_stop(self, service_id, force=False):
            self.calls.append(("service_stop", service_id, force))
            return {"success": True}

        def service_restart(self, service_id, force=False):
            self.calls.append(("service_restart", service_id, force))
            return {"success": True}

    daemon = _Daemon()
    client = _client(daemon)
    headers = _headers(client)
    for command_id in ("runtime.service.stop", "runtime.service.restart"):
        response = client.post(
            "/commands/actions/start",
            headers=headers,
            json={"request_id": command_id, "command_id": command_id,
                  "parameters": {"service_id": "micro_ros_agent", "force": True}},
        ).json()
        assert response["accepted"] is True
    assert ("service_stop", "micro_ros_agent", True) in daemon.calls
    assert ("service_restart", "micro_ros_agent", True) in daemon.calls


# -- stop reasons, lifecycle notes and the daemon's PX4 log refusal ----------------


def test_a_stop_reason_is_passed_to_the_daemon_and_left_out_without_one():
    daemon = _FakeDaemonClient()
    client = _client(daemon)
    headers = _headers(client)
    for request_id, parameters in (
        ("r-plain", {"cleanup": True}),
        ("r-reason", {"cleanup": True, "reason": "operator stop"}),
    ):
        response = client.post(
            "/commands/actions/start",
            headers=headers,
            json={"request_id": request_id, "command_id": "runtime.stop", "parameters": parameters},
        ).json()
        assert response["accepted"] is True
    stops = [call[1] for call in daemon.calls if call[0] == "stop"]
    assert "reason" not in stops[0]
    assert stops[1]["reason"] == "operator stop"


class _FlightDataDaemonClient(_FakeDaemonClient):
    def flight_data_status(self):
        return daemon_flight_data(profile="real")


def test_runtime_status_carries_the_iii_state_and_the_daemons_flight_data():
    daemon = _FlightDataDaemonClient()
    app = create_app(
        settings=RuntimeApiSettings(runtime_id="test-runtime", runtime_name="Test Runtime", profile="real"),
        system_adapter=RuntimeSystemAdapter(daemon_client=daemon, systemd=_FakeSystemd()),
    )
    app.state.observe_iii_lifecycle()
    client = TestClient(app)
    status = client.post(
        "/commands/actions/start",
        headers=_headers(client),
        json={"request_id": "r-status", "command_id": "runtime.status"},
    ).json()
    daemon_result = status["result"]["daemon"]
    assert daemon_result["booted"] is True
    assert daemon_result["iii_state"] in {"running", "unknown"}
    # The daemon's flight data: `iii system status` shows it from here.
    assert daemon_result["flight_data"]["px4_log"]["state"] == "idle"
    assert "auto_stop" not in daemon_result



def test_one_lifecycle_observation_reads_the_daemon_status_once():
    """The 1 Hz observation shares one runtime_status between its readers (a daemon request each)."""
    daemon = _FlightDataDaemonClient()
    app = create_app(
        settings=RuntimeApiSettings(runtime_id="test-runtime", runtime_name="Test Runtime", profile="real"),
        system_adapter=RuntimeSystemAdapter(daemon_client=daemon, systemd=_FakeSystemd()),
    )
    daemon.calls.clear()
    app.state.observe_iii_lifecycle()
    assert daemon.calls.count(("runtime_status",)) == 1
    # The next observation reads it again.
    app.state.observe_iii_lifecycle()
    assert daemon.calls.count(("runtime_status",)) == 2


class _Listener:
    def __init__(self, notes=None):
        self.notes = notes
        self.calls = []

    def command_started(self, command_id):
        self.calls.append(("started", command_id))
        return self.notes

    def command_finished(self, command_id):
        self.calls.append(("finished", command_id))


def _handlers(daemon, listener):
    from iii_drone_runtime.api.events import RuntimeEventLog
    from iii_drone_runtime.api.runtime_commands import RuntimeCommandHandlers

    return RuntimeCommandHandlers(
        daemon_client=daemon, event_log=RuntimeEventLog(), lifecycle_listener=listener
    )


def _request(command_id, parameters=None):
    from iii_drone_contracts import CommandRequest

    return CommandRequest(request_id=f"r-{command_id}", command_id=command_id, parameters=parameters or {})


def test_lifecycle_commands_are_bracketed():
    listener = _Listener(notes={"note": "x"})
    daemon = _FakeDaemonClient()
    handlers = _handlers(daemon, listener)
    response = handlers.handle(_request("runtime.start"))
    assert response.accepted is True
    assert response.result["note"] == "x"
    assert listener.calls == [("started", "runtime.start"), ("finished", "runtime.start")]
    # Read-only commands are not lifecycle commands.
    handlers.handle(_request("runtime.status"))
    assert len(listener.calls) == 2


class _DownloadingDaemonClient(_FakeDaemonClient):
    """The daemon while the log PX4 closed at the cut still downloads."""

    MESSAGE = "PX4 log 2026-12-02_14-03-01Z.ulg still downloading: 40 %, about 42 s left"

    def _refuse(self, command):
        from iii_drone_runtime.daemon.client import DaemonCommandRefused

        self.calls.append((command, "refused"))
        raise DaemonCommandRefused(
            self.MESSAGE,
            code="PX4_LOG_DOWNLOAD_IN_PROGRESS",
            response={"ok": False, "code": "PX4_LOG_DOWNLOAD_IN_PROGRESS", "error": self.MESSAGE, "px4_log": blocking_px4_log()},
        )

    def boot(self, profile):
        self._refuse("boot")

    def start(self, **kwargs):
        self._refuse("start")

    def restart(self, **kwargs):
        self._refuse("restart")

    def shutdown(self, **kwargs):
        self._refuse("shutdown")


def test_a_daemon_refusal_while_the_px4_log_downloads_is_a_clear_rejection():
    listener = _Listener()
    handlers = _handlers(_DownloadingDaemonClient(), listener)
    for command_id in ("runtime.boot", "runtime.start", "runtime.restart", "runtime.shutdown"):
        response = handlers.handle(_request(command_id))
        assert response.accepted is False, command_id
        assert response.message == _DownloadingDaemonClient.MESSAGE
        assert response.rejection.code == "conflict"
        assert response.rejection.retryable is True
        assert response.rejection.details["daemon_code"] == "PX4_LOG_DOWNLOAD_IN_PROGRESS"
        assert response.rejection.details["px4_log"]["file"] == "2026-12-02_14-03-01Z.ulg"
        assert response.result["px4_log"]["blocking"] is True
    # Every one still left the lifecycle bracket.
    assert listener.calls.count(("started", "runtime.boot")) == listener.calls.count(("finished", "runtime.boot")) == 1


def test_the_refusal_reaches_the_gui_and_the_cli_unchanged():
    client = _client(_DownloadingDaemonClient())
    browser = client.post(
        "/commands/actions/start",
        headers=_headers(client),
        json={"request_id": "r-restart", "command_id": "runtime.restart"},
    ).json()
    cli = client.post(
        "/cli/commands",
        json={"request_id": "r-boot", "command_id": "runtime.boot", "parameters": {"profile": "real"}},
    ).json()
    for response in (browser, cli):
        assert response["accepted"] is False
        assert response["rejection"]["message"] == _DownloadingDaemonClient.MESSAGE
        assert response["rejection"]["details"]["daemon_code"] == "PX4_LOG_DOWNLOAD_IN_PROGRESS"
    events = client.get("/events/recent").json()
    assert any(_DownloadingDaemonClient.MESSAGE in event["message"] for event in events)


def test_a_failing_lifecycle_command_still_finishes():
    class _Failing(_FakeDaemonClient):
        def start(self, **kwargs):
            raise RuntimeError("boom")

    listener = _Listener()
    response = _handlers(_Failing(), listener).handle(_request("runtime.start"))
    assert response.accepted is False and response.message == "boom"
    assert listener.calls == [("started", "runtime.start"), ("finished", "runtime.start")]


def _without_progress(arguments: dict) -> dict:
    """A daemon call's arguments without its lifecycle progress fields (operation id, source, title)."""
    return {key: value for key, value in arguments.items() if key not in ("operation_id", "source", "title", "hold_open")}

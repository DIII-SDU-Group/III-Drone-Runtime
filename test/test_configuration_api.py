import uuid
from types import SimpleNamespace
import hashlib
import json

import pytest
from fastapi.testclient import TestClient

from iii_drone_contracts import (
    CommandId,
    ConfigurationApplyRequest,
    ConfigurationApplyResponse,
    ConfigurationManifest,
    ConfigurationStatus,
    ParameterApplyResult,
    ParameterDefinition,
    ParameterEdit,
    ParameterGroup,
    ParameterNode,
    ParameterValueType,
    RestartRequired,
    VehicleDomainState,
    SnapshotOperationResponse,
    SnapshotDownloadRequest,
    SnapshotSaveRequest,
    SnapshotSummary,
)
from iii_drone_contracts.envelopes import Freshness, SourceAvailability
from iii_drone_runtime.api.app import RuntimeApiSettings, create_app
from iii_drone_runtime.api import configuration as configuration_module
from iii_drone_runtime.api.configuration import (
    ConfigurationPermission,
    ConfigurationRuntimeController,
    ConfigurationServerUnavailable,
    RosConfigurationServerAdapter,
    UnavailableConfigurationServerAdapter,
    _decode_canonical_object,
    _manifest_from_configuration_server_payload,
    _validate_session_status,
    _validate_transaction_result,
)
from iii_drone_runtime.api.mission_status import MissionStatusCache
from iii_drone_runtime.api.operation_status import CustomOperationStatusCache


def test_journal_batch_accepts_empty_page_at_authoritative_head():
    configuration_module._validate_journal_batch(
        {
            "schema": "iii.configuration-journal-batch/v1",
            "session": {
                "session_id": "a" * 64,
                "baseline_id": "b" * 64,
                "target_id": "sim",
                "runtime_profile": "sim",
                "release_id": "c" * 64,
                "workspace_id": "workspace-test",
                "manifest_id": "d" * 64,
                "created_at": "2026-08-27T12:00:00Z",
                "updated_at": "2026-08-27T12:00:03Z",
                "revision": 6,
            },
            "baseline_values": {},
            "after_sequence": 12,
            "through_sequence": 12,
            "head_sequence": 12,
            "head_checksum": "e" * 64,
            "entries": [],
            "complete": True,
        }
    )


class _FakeConfigurationServer:
    def __init__(self):
        self.current_snapshot_id = "tracked/default.yaml"
        self.default_snapshot_id = "tracked/default.yaml"
        self.values = {
            "/control/gains/p": 1.5,
            "/control/gains/i": 0.3,
            "/control/static_frame": "map",
            "/control/immutable_name": "alpha",
        }
        self.snapshots = {
            "tracked/default.yaml": dict(self.values),
            "snapshots/tuned.yaml": {**self.values, "/control/gains/p": 2.0},
        }
        self.applied = []
        self.saved = []
        self.loaded = []
        self.defaults = []
        self.pending = {}
        self.revision = 0
        self.session_id = "a" * 64

    def manifest(self):
        status = self._status()
        snapshots = self.list_snapshots()
        return ConfigurationManifest(
            nodes=[
                ParameterNode(
                    node_id="controller",
                    label="Controller",
                    groups=[
                        ParameterGroup(
                            node_id="controller",
                            group_id="control/gains",
                            label="Control Gains",
                            parameters=[
                                ParameterDefinition(
                                    node_id="controller",
                                    group_id="control/gains",
                                    name="/control/gains/p",
                                    value_type=ParameterValueType.FLOAT,
                                    current_value=self.values["/control/gains/p"],
                                    loaded_value=self.snapshots[
                                        self.current_snapshot_id
                                    ]["/control/gains/p"],
                                    default_value=self.snapshots[
                                        self.default_snapshot_id
                                    ]["/control/gains/p"],
                                ),
                                ParameterDefinition(
                                    node_id="controller",
                                    group_id="control/gains",
                                    name="/control/gains/i",
                                    value_type=ParameterValueType.FLOAT,
                                    current_value=self.values["/control/gains/i"],
                                    loaded_value=self.snapshots[
                                        self.current_snapshot_id
                                    ]["/control/gains/i"],
                                    default_value=self.snapshots[
                                        self.default_snapshot_id
                                    ]["/control/gains/i"],
                                ),
                            ],
                        ),
                        ParameterGroup(
                            node_id="controller",
                            group_id="control",
                            label="Control",
                            parameters=[
                                ParameterDefinition(
                                    node_id="controller",
                                    group_id="control",
                                    name="/control/static_frame",
                                    value_type=ParameterValueType.STRING,
                                    current_value=self.values["/control/static_frame"],
                                    restart_required=RestartRequired.NODE,
                                ),
                                ParameterDefinition(
                                    node_id="controller",
                                    group_id="control",
                                    name="/control/immutable_name",
                                    value_type=ParameterValueType.STRING,
                                    current_value=self.values[
                                        "/control/immutable_name"
                                    ],
                                    active_value=self.values["/control/immutable_name"],
                                    persisted_value=self.pending.get(
                                        "/control/immutable_name",
                                        self.values["/control/immutable_name"],
                                    ),
                                    restart_required=RestartRequired.RUNTIME,
                                    constant=True,
                                ),
                            ],
                        ),
                    ],
                )
            ],
            loaded_snapshot=SnapshotSummary(
                snapshot_id=self.current_snapshot_id,
                label=self.current_snapshot_id,
                is_loaded=True,
                is_default=self.current_snapshot_id == self.default_snapshot_id,
            ),
            default_snapshot=SnapshotSummary(
                snapshot_id=self.default_snapshot_id,
                label=self.default_snapshot_id,
                is_default=True,
                is_loaded=self.current_snapshot_id == self.default_snapshot_id,
            ),
            available_snapshots=snapshots,
            status=status,
        )

    def apply(self, request: ConfigurationApplyRequest):
        results = []
        for edit in request.edits:
            self.applied.append(edit)
            if edit.name == "/control/immutable_name":
                self.pending[edit.name] = edit.value
            else:
                self.values[edit.name] = edit.value
            results.append(
                ParameterApplyResult(
                    node_id=edit.node_id,
                    name=edit.name,
                    success=True,
                    applied_value=edit.value,
                    persisted_value=edit.value,
                    restart_required=(
                        RestartRequired.RUNTIME
                        if edit.name == "/control/immutable_name"
                        else (
                            RestartRequired.NODE
                            if edit.name == "/control/static_frame"
                            else RestartRequired.NONE
                        )
                    ),
                )
            )
        self.current_snapshot_id = "snapshots/runtime_parameters_test.yaml"
        self.snapshots[self.current_snapshot_id] = dict(self.values)
        self.revision += 1
        return ConfigurationApplyResponse(
            ok=all(result.success for result in results),
            results=results,
            status=self._status(),
            session_id=self.session_id,
            transaction_id=f"{self.revision:x}" * 64,
            revision=self.revision,
            transaction_status="committed",
        )

    def activate_pending_boot_parameters(self):
        names = sorted(self.pending)
        self.values.update(self.pending)
        self.pending.clear()
        return {"success": True, "activated_parameter_names": names}

    def save_snapshot(self, request):
        snapshot_id = request.overwrite_snapshot_id or f"snapshots/{request.label}.yaml"
        self.saved.append(request)
        self.snapshots[snapshot_id] = dict(self.values)
        self.current_snapshot_id = snapshot_id
        return SnapshotOperationResponse(
            ok=True,
            snapshot=SnapshotSummary(
                snapshot_id=snapshot_id, label=snapshot_id, is_loaded=True
            ),
            status=self._status(),
        )

    def load_snapshot(self, request):
        self.loaded.append(request.snapshot_id)
        self.values = dict(self.snapshots[request.snapshot_id])
        self.current_snapshot_id = request.snapshot_id
        return SnapshotOperationResponse(
            ok=True,
            snapshot=SnapshotSummary(
                snapshot_id=request.snapshot_id, label=request.snapshot_id
            ),
            status=self._status(),
        )

    def list_snapshots(self):
        return [
            SnapshotSummary(
                snapshot_id=snapshot_id,
                label=snapshot_id,
                is_default=snapshot_id == self.default_snapshot_id,
                is_loaded=snapshot_id == self.current_snapshot_id,
            )
            for snapshot_id in sorted(self.snapshots)
        ]

    def download_snapshot(self, request):
        return {
            "snapshot_id": request.snapshot_id,
            "content_type": "application/x-yaml",
            "content": f"snapshot: {request.snapshot_id}\n",
            "download_supported": True,
        }

    def set_default_snapshot(self, request):
        self.defaults.append(request.snapshot_id)
        self.default_snapshot_id = request.snapshot_id
        return SnapshotOperationResponse(
            ok=True,
            snapshot=SnapshotSummary(
                snapshot_id=request.snapshot_id, label=request.snapshot_id
            ),
            status=self._status(),
        )

    def _status(self):
        unsaved = self.current_snapshot_id.startswith("snapshots/runtime_parameters_")
        return ConfigurationStatus(
            configuration_server_available=True,
            unsaved=unsaved,
            non_default=self.current_snapshot_id != self.default_snapshot_id
            and not unsaved,
            loaded_snapshot_id=self.current_snapshot_id,
            default_snapshot_id=self.default_snapshot_id,
            pending_restart=bool(self.pending),
            pending_constant_names=sorted(self.pending),
            tuning_session_id=self.session_id if self.revision else None,
            tuning_baseline_id="b" * 64 if self.revision else None,
            tuning_target_id="sim",
            tuning_runtime_profile="sim",
            tuning_release_id="c" * 64,
            tuning_workspace_id="workspace-test",
            tuning_manifest_id="d" * 64,
            tuning_revision=self.revision,
            tuning_journal_sequence=self.revision * 2,
            tuning_journal_checksum="e" * 64 if self.revision else None,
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


def _operation_cache(*, active=False):
    cache = CustomOperationStatusCache()
    cache.handle_message(
        SimpleNamespace(
            operation_state_label="active" if active else "ready",
            operation_active=active,
            active_operation="hover" if active else "",
            custom_operation_modes_registered=True,
            required_modes=["CustomOperation"],
            registered_modes=["CustomOperation"],
            owned_mode="CustomOperation",
            control_owner="custom_operation" if active else "",
            cancel_available=active,
            degraded=False,
            degraded_reasons=[],
        )
    )
    return cache


def _vehicle_provider(
    *, armed=False, in_air=False, mode="hold", fresh=True, available=True
):
    state = VehicleDomainState(
        freshness=Freshness.FRESH if fresh else Freshness.STALE,
        source_availability=(
            SourceAvailability.AVAILABLE
            if available
            else SourceAvailability.UNAVAILABLE
        ),
        armed=armed,
        in_air=in_air,
        nav_state=mode,
    )
    return SimpleNamespace(
        state=lambda: state,
        dangerous_command_rejection_reason=lambda: None,
    )


def _client(
    adapter, *, mission_active=False, operation_active=False, vehicle_provider=None,
    profile="real",
):
    if vehicle_provider is None:
        mode = (
            "mission"
            if mission_active
            else "custom_operation" if operation_active else "hold"
        )
        vehicle_provider = _vehicle_provider(mode=mode)
    return TestClient(
        create_app(
            settings=RuntimeApiSettings(
                runtime_id="test-runtime",
                runtime_name="Test Runtime",
                lease_timeout_seconds=60.0,
                profile=profile,
            ),
            mission_status=_mission_cache(active=mission_active),
            operation_status=_operation_cache(active=operation_active),
            configuration_adapter=adapter,
            px4_state_provider=vehicle_provider,
        )
    )


def _headers(client):
    token = client.post("/session/login", json={}).json()[
        "session_token"
    ]
    return {"Authorization": f"Bearer {token}"}


def test_ros_configuration_adapter_resolves_runtime_node_lazily_and_rebuilds_clients(
    monkeypatch,
):
    first_node = object()
    second_node = object()
    current_node = [None]
    created_with = []

    class _Client:
        def wait_for_service(self, timeout_sec):
            return True

    def create_client(node, service_type, service_name):
        del service_type, service_name
        created_with.append(node)
        return _Client()

    monkeypatch.setattr(configuration_module, "create_reentrant_client", create_client)
    adapter = RosConfigurationServerAdapter(node_provider=lambda: current_node[0])

    with pytest.raises(RuntimeError, match="runtime ROS node is unavailable"):
        adapter._call_service("GetParameterYaml", "get_parameter_yaml")

    current_node[0] = first_node
    adapter._call_service("GetParameterYaml", "get_parameter_yaml")
    adapter._call_service("GetParameterYaml", "get_parameter_yaml")
    current_node[0] = second_node
    adapter._call_service("GetParameterYaml", "get_parameter_yaml")

    assert created_with == [first_node, second_node]


def test_ros_configuration_transaction_uses_long_response_timeout(monkeypatch):
    observed = {}

    class _Client:
        def wait_for_service(self, timeout_sec):
            return True

        def call_async(self, request):
            return request

    monkeypatch.setattr(
        configuration_module,
        "create_reentrant_client",
        lambda *_args, **_kwargs: _Client(),
    )

    def wait_for_response(client, request, *, timeout_sec, label):
        del client, label
        observed["timeout_sec"] = timeout_sec
        return request

    monkeypatch.setattr(
        configuration_module, "wait_for_service_response", wait_for_response
    )
    adapter = RosConfigurationServerAdapter(node=object())
    service = adapter._call_service(
        "ApplyConfigurationTransaction",
        "apply_configuration_transaction",
        response_timeout_sec=configuration_module.CONFIGURATION_TRANSACTION_TIMEOUT_SECONDS,
    )

    request = service["request"]
    assert service["call"](request) is request
    assert observed["timeout_sec"] == 30.0


def test_manifest_cache_covers_one_bounded_gc_mirror_transaction():
    assert configuration_module.MANIFEST_CACHE_TTL_SECONDS >= 15.0


def test_ros_configuration_adapter_caches_manifest_and_invalidates_after_mutation(
    monkeypatch,
):
    adapter = RosConfigurationServerAdapter(node=object())
    calls = {"yaml": 0, "files": 0, "snapshots": 0, "pending": 0, "session": 0}

    def load_yaml(_service_type, service_name, _response_attr):
        calls["yaml"] += 1
        if service_name == "get_parameter_yaml":
            return {"control": {"gain": {"type": "float", "value": 1.0}}}
        return {"/control/gain": ["/controller"]}

    def current_files():
        calls["files"] += 1
        return "tracked/default.yaml", "tracked/default.yaml"

    def snapshots():
        calls["snapshots"] += 1
        return []

    def call_service(_service_type, service_name):
        assert service_name in {
            "get_pending_boot_parameters",
            "get_configuration_session",
        }
        calls[
            "pending" if service_name == "get_pending_boot_parameters" else "session"
        ] += 1
        return {
            "request": object(),
            "call": lambda _request: (
                SimpleNamespace(pending_parameters_yaml="{}")
                if service_name == "get_pending_boot_parameters"
                else SimpleNamespace(
                    success=True,
                    message="",
                    session_json=json.dumps(
                        {
                            "schema": "iii.configuration-session-status/v1",
                            "session_id": None,
                            "baseline_id": None,
                            "target_id": "sim",
                            "runtime_profile": "sim",
                            "release_id": "a" * 64,
                            "workspace_id": "workspace-test",
                            "manifest_id": "b" * 64,
                            "revision": 0,
                            "wal_sequence": 0,
                            "wal_checksum": None,
                            "created_at": None,
                            "updated_at": None,
                            "active_values": {},
                            "persisted_values": {},
                            "pending_boot_values": {},
                            "divergent": False,
                            "divergent_observations": {},
                            "last_result": None,
                        },
                        sort_keys=True,
                        separators=(",", ":"),
                    ),
                )
            ),
        }

    monkeypatch.setattr(adapter, "_load_yaml_service", load_yaml)
    monkeypatch.setattr(adapter, "_current_files", current_files)
    monkeypatch.setattr(adapter, "list_snapshots", snapshots)
    monkeypatch.setattr(adapter, "_call_service", call_service)

    first = adapter.manifest()
    first.nodes.clear()
    second = adapter.manifest()

    assert len(second.nodes) == 1
    assert calls == {"yaml": 2, "files": 1, "snapshots": 1, "pending": 1, "session": 1}

    adapter._invalidate_manifest()
    adapter.manifest()
    assert calls == {"yaml": 4, "files": 2, "snapshots": 2, "pending": 2, "session": 2}

    # A change the server announces on its active-set feed (also one made by
    # a writer that bypasses this API: MCP, ROS services) makes the cached
    # manifest stale at once, not after the TTL (E5, workstation 2026-12-10).
    adapter._on_active_set(object())
    adapter.manifest()
    assert calls == {"yaml": 6, "files": 3, "snapshots": 3, "pending": 3, "session": 3}
    adapter.manifest()
    assert calls == {"yaml": 6, "files": 3, "snapshots": 3, "pending": 3, "session": 3}

    # Read-only lookups (mission state, several per vehicle-control refresh)
    # use the cached manifest without copying it.
    def copy_refused(*_args, **_kwargs):
        raise AssertionError("a read-only lookup copied the manifest")

    monkeypatch.setattr(type(second), "model_copy", copy_refused)
    gain = configuration_module.manifest_parameter_value(adapter._cached_manifest(), "/control/gain")
    assert gain is not None
    assert adapter.manifest_parameter_values(("/control/gain", "/control/missing")) == {
        "/control/gain": gain,
        "/control/missing": None,
    }
    assert configuration_module.manifest_parameter_values(adapter, ("/control/gain",)) == {
        "/control/gain": gain
    }
    assert calls == {"yaml": 6, "files": 3, "snapshots": 3, "pending": 3, "session": 3}


def test_configuration_transport_rejects_noncanonical_or_extended_session_status():
    status = {
        "schema": "iii.configuration-session-status/v1",
        "session_id": None,
        "baseline_id": None,
        "target_id": "sim",
        "runtime_profile": "sim",
        "release_id": "a" * 64,
        "workspace_id": "workspace-test",
        "manifest_id": "b" * 64,
        "revision": 0,
        "wal_sequence": 0,
        "wal_checksum": None,
        "created_at": None,
        "updated_at": None,
        "active_values": {},
        "persisted_values": {},
        "pending_boot_values": {},
        "divergent": False,
        "divergent_observations": {},
        "last_result": None,
    }
    pretty = json.dumps(status, indent=2)
    with pytest.raises(RuntimeError, match="canonical JSON object"):
        _decode_canonical_object(pretty, label="configuration tuning session status")

    status["untrusted_authority"] = True
    with pytest.raises(RuntimeError, match="fields are invalid"):
        _validate_session_status(status)


def test_configuration_transport_rejects_malformed_transaction_result():
    result = {
        "schema": "iii.configuration-transaction-result/v1",
        "ok": True,
        "status": "committed",
        "session_id": "a" * 64,
        "transaction_id": "b" * 64,
        "request_id": "request-batch",
        "revision": 1,
        "reason": None,
        "observed_values": {},
        "results": [],
        "persistence_reference": "snapshots/runtime.yaml",
        "idempotent_replay": False,
    }
    _validate_transaction_result(result)

    result["status"] = "accepted-by-display-text"
    with pytest.raises(RuntimeError, match="values are invalid"):
        _validate_transaction_result(result)


def test_ros_configuration_adapter_returns_verified_snapshot_download(monkeypatch):
    adapter = RosConfigurationServerAdapter(node=object())
    content = "/**:\n  ros__parameters:\n    gain: 2.0\n"
    checksum = hashlib.sha256(content.encode("utf-8")).hexdigest()
    monkeypatch.setattr(
        adapter,
        "_call_service",
        lambda service_type, service_name: {
            "request": SimpleNamespace(file=""),
            "call": lambda request: SimpleNamespace(
                success=True,
                message="",
                parameter_yaml=content,
                content_sha256=checksum,
            ),
        },
    )

    downloaded = adapter.download_snapshot(
        SnapshotDownloadRequest(snapshot_id="snapshots/tuned.yaml")
    )

    assert downloaded == {
        "snapshot_id": "snapshots/tuned.yaml",
        "content_type": "application/x-yaml",
        "content": content,
        "content_sha256": checksum,
        "download_supported": True,
    }


def test_ros_configuration_adapter_uses_one_revision_bound_batch_service(monkeypatch):
    adapter = RosConfigurationServerAdapter(node=object())
    manifest = ConfigurationManifest(
        status=ConfigurationStatus(
            configuration_server_available=True,
            tuning_revision=4,
        ),
        nodes=[
            ParameterNode(
                node_id="controller",
                label="Controller",
                groups=[
                    ParameterGroup(
                        group_id="control",
                        label="Control",
                        node_id="controller",
                        parameters=[
                            ParameterDefinition(
                                node_id="controller",
                                group_id="control",
                                name="/control/gain",
                                value_type=ParameterValueType.FLOAT,
                                current_value=1.0,
                            )
                        ],
                    )
                ],
            )
        ],
    )
    captured = []

    def call(request):
        captured.append(json.loads(request.request_json))
        result = {
            "schema": "iii.configuration-transaction-result/v1",
            "ok": True,
            "status": "committed",
            "session_id": "a" * 64,
            "transaction_id": "b" * 64,
            "request_id": "request-batch",
            "revision": 5,
            "reason": None,
            "observed_values": {"/control/gain": 2.0},
            "results": [
                {
                    "node_id": "controller",
                    "name": "/control/gain",
                    "success": True,
                    "message": "applied, read back, and persisted",
                    "applied_value": 2.0,
                    "persisted_value": 2.0,
                    "restart_required": "none",
                }
            ],
            "persistence_reference": "snapshots/runtime.yaml",
            "idempotent_replay": False,
        }
        return SimpleNamespace(
            success=True,
            message="",
            result_json=json.dumps(result, sort_keys=True, separators=(",", ":")),
        )

    monkeypatch.setattr(adapter, "manifest", lambda: manifest.model_copy(deep=True))

    def call_service(service_type, service_name, *, response_timeout_sec):
        assert (
            response_timeout_sec
            == configuration_module.CONFIGURATION_TRANSACTION_TIMEOUT_SECONDS
        )
        if (service_type, service_name) != (
            "ApplyConfigurationTransaction",
            "apply_configuration_transaction",
        ):
            pytest.fail("per-key configuration service was used")
        return {
            "request": SimpleNamespace(request_json=""),
            "call": call,
        }

    monkeypatch.setattr(adapter, "_call_service", call_service)

    response = adapter.apply(
        ConfigurationApplyRequest(
            edits=[
                ParameterEdit(node_id="controller", name="/control/gain", value=2.0)
            ],
            request_id="request-batch",
            expected_revision=4,
            operator_id="operator-batch",
        )
    )

    assert response.ok is True and response.revision == 5
    assert captured == [
        {
            "schema": "iii.configuration-transaction-request/v1",
            "request_id": "request-batch",
            "expected_revision": 4,
            "operator_id": "operator-batch",
            "edits": [
                {
                    "node_id": "controller",
                    "name": "/control/gain",
                    "value": 2.0,
                }
            ],
        }
    ]


def test_manifest_permissions_are_evaluated_once_per_parameter_class():
    adapter = _FakeConfigurationServer()

    class _Gate:
        def __init__(self):
            self.calls = []

        def mutating_permission(self, *, constant=False, live_apply=False):
            self.calls.append((constant, live_apply))
            return ConfigurationPermission(allowed=True, reasons=[])

    gate = _Gate()
    controller = ConfigurationRuntimeController(adapter=adapter, permission_gate=gate)

    manifest = controller.manifest()

    assert manifest.nodes
    # Runtime-editable, boot-only and constant parameters.
    assert gate.calls == [(False, True), (False, False), (True, False)]


def test_configuration_manifest_and_status_expose_restart_metadata_and_badges():
    adapter = _FakeConfigurationServer()
    client = _client(adapter)
    headers = _headers(client)

    manifest = client.get("/configuration/manifest", headers=headers).json()
    status = client.get("/configuration/status", headers=headers).json()

    parameters = {
        parameter["name"]: parameter
        for node in manifest["nodes"]
        for group in node["groups"]
        for parameter in group["parameters"]
    }
    assert parameters["/control/static_frame"]["restart_required"] == "node"
    assert parameters["/control/immutable_name"]["restart_required"] == "runtime"
    assert parameters["/control/immutable_name"]["readonly"] is False
    assert parameters["/control/immutable_name"]["constant"] is True
    assert parameters["/control/immutable_name"]["apply_allowed"] is True
    assert manifest["status"]["badges"] == []
    assert status["active_snapshot_id"] == "tracked/default.yaml"
    assert status["latest"]["permissions"]["writes_allowed"] is True


def test_divergent_configuration_blocks_parameter_and_snapshot_mutations():
    adapter = _FakeConfigurationServer()
    original_manifest = adapter.manifest

    def divergent_manifest():
        manifest = original_manifest()
        manifest.status.configuration_divergent = True
        manifest.status.divergent_observations = {"/control/gains/p": 9.0}
        return manifest

    adapter.manifest = divergent_manifest
    controller = ConfigurationRuntimeController(
        adapter=adapter,
        permission_gate=SimpleNamespace(
            mutating_permission=lambda **_kwargs: ConfigurationPermission(
                allowed=True, reasons=[]
            )
        ),
    )

    manifest = controller.manifest()
    parameters = [
        parameter
        for node in manifest.nodes
        for group in node.groups
        for parameter in group.parameters
    ]
    assert parameters and all(not parameter.apply_allowed for parameter in parameters)
    assert all(
        any(
            "configuration is divergent" in reason
            for reason in parameter.apply_rejection_reasons
        )
        for parameter in parameters
    )

    saved = controller.save_snapshot(SnapshotSaveRequest(label="must-not-save"))
    assert saved.ok is False
    assert "configuration is divergent" in saved.message
    assert adapter.saved == []


def test_configuration_server_payload_is_normalized_without_local_parameter_files():
    manifest = _manifest_from_configuration_server_payload(
        raw_manifest={
            "control": {
                "gains": {
                    "p": {
                        "type": "float",
                        "value": 1.5,
                        "min": 0.0,
                        "max": 10.0,
                        "description": "P gain",
                    }
                },
                "static_frame": {"type": "string", "value": "map", "static": True},
                "immutable_name": {
                    "type": "string",
                    "value": "alpha",
                    "constant": True,
                },
                "dependent_limit": {
                    "type": "float",
                    "value": 2.0,
                    "min": "/control/gains/p + 0.5",
                },
            }
        },
        declared_parameters={
            "/control/gains/p": ["/controller"],
            "/control/static_frame": ["/controller"],
            "/control/immutable_name": ["/controller"],
            "/control/dependent_limit": ["/controller"],
        },
        current_snapshot_id="snapshots/runtime_parameters_test.yaml",
        default_snapshot_id="tracked/default.yaml",
        available_snapshots=[],
        pending_boot_values={"/control/immutable_name": "beta"},
        tuning_session={
            "session_id": "a" * 64,
            "baseline_id": "b" * 64,
            "revision": 7,
            "divergent": True,
            "divergent_observations": {"/control/gains/p": 1.7},
        },
    )

    parameters = {
        parameter.name: parameter
        for node in manifest.nodes
        for group in node.groups
        for parameter in group.parameters
    }
    assert manifest.nodes[0].node_id == "controller"
    assert parameters["/control/gains/p"].constraints.minimum == 0.0
    assert parameters["/control/dependent_limit"].constraints.minimum is None
    assert (
        parameters["/control/dependent_limit"].constraints.minimum_expression
        == "/control/gains/p + 0.5"
    )
    assert parameters["/control/static_frame"].restart_required == "node"
    assert parameters["/control/immutable_name"].restart_required == "runtime"
    assert parameters["/control/immutable_name"].constant is True
    assert manifest.status.unsaved is True
    assert manifest.status.badges == ["Restart required", "Unsaved"]
    assert manifest.status.tuning_revision == 7
    assert manifest.status.pending_boot_values == {"/control/immutable_name": "beta"}
    assert manifest.status.configuration_divergent is True


@pytest.mark.parametrize(
    "schema_type, value, expected",
    [
        ("bool", True, ParameterValueType.BOOL),
        ("int", 3, ParameterValueType.INTEGER),
        ("float", 3.0, ParameterValueType.FLOAT),
        ("string", "map", ParameterValueType.STRING),
        ("bool_array", [True, False], ParameterValueType.BOOL_ARRAY),
        ("int_array", [1, 2], ParameterValueType.INTEGER_ARRAY),
        ("float_array", [1.0, 2.5], ParameterValueType.FLOAT_ARRAY),
        ("string_array", ["a"], ParameterValueType.STRING_ARRAY),
    ],
)
def test_every_schema_type_maps_to_its_manifest_value_type(schema_type, value, expected):
    # The GUI edits by value_type; a schema type without its own manifest
    # type would be edited as a string.
    manifest = _manifest_from_configuration_server_payload(
        raw_manifest={"control": {"p": {"type": schema_type, "value": value}}},
        declared_parameters={"/control/p": ["/controller"]},
        current_snapshot_id=None,
        default_snapshot_id=None,
        available_snapshots=[],
    )

    parameter = manifest.nodes[0].groups[0].parameters[0]
    assert parameter.value_type == expected
    assert parameter.current_value == value


def _apply(client, headers, body, *, request_id=None, operator_id=None):
    """configuration.apply through the dispatcher (the GUI's path); the apply response."""
    parameters = {key: value for key, value in body.items() if key not in ("request_id", "operator_id")}
    response = client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": request_id or body.get("request_id") or f"apply-{uuid.uuid4().hex}",
            "command_id": CommandId.CONFIGURATION_APPLY.value,
            "client_label": operator_id or body.get("operator_id") or "operator",
            "parameters": parameters,
        },
    )
    assert response.status_code == 200, response.text
    payload = response.json()
    result = payload.get("result") or {}
    return result.get("configuration", result)


def _load(client, headers, snapshot_id):
    """configuration.snapshot.load through the dispatcher; the snapshot response."""
    payload = client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": f"load-{uuid.uuid4().hex}",
            "command_id": CommandId.CONFIGURATION_LOAD_SNAPSHOT.value,
            "parameters": {"snapshot_id": snapshot_id},
        },
    ).json()
    result = payload.get("result") or {}
    return result.get("configuration", result)


def test_configuration_apply_returns_per_parameter_results_and_unsaved_state():
    adapter = _FakeConfigurationServer()
    client = _client(adapter)
    headers = _headers(client)

    payload = _apply(
        client,
        headers,
        {
            "edits": [
                {"node_id": "controller", "name": "/control/gains/p", "value": 1.7},
                {
                    "node_id": "controller",
                    "name": "/control/immutable_name",
                    "value": "beta",
                },
            ]
        },
    )
    status = client.get("/configuration/status", headers=headers).json()

    assert payload["ok"] is True
    assert payload["results"][0]["success"] is True
    assert payload["results"][1]["success"] is True
    assert payload["results"][1]["restart_required"] == "runtime"
    assert status["unsaved"] is True
    assert status["latest"]["manifest"]["status"]["badges"] == [
        "Restart required",
        "Unsaved",
    ]


def test_committed_revision_is_published_once_with_authoritative_full_state():
    adapter = _FakeConfigurationServer()
    client = _client(adapter)
    headers = _headers(client)

    response = _apply(
        client,
        headers,
        {
            "request_id": "revision-event-1",
            "expected_revision": 0,
            "operator_id": "operator-test",
            "edits": [
                {"node_id": "controller", "name": "/control/gains/p", "value": 1.7}
            ],
        },
    )
    events = client.get("/events/recent", headers=headers).json()
    revisions = [
        event for event in events if event["category"] == "configuration_revision"
    ]
    state_value = client.get("/configuration/status", headers=headers).json()

    assert response["ok"] is True
    assert len(revisions) == 1
    assert revisions[0]["details"] == {
        "schema": "iii.configuration-revision-event/v1",
        "session_id": "a" * 64,
        "transaction_id": "1" * 64,
        "revision": 1,
        "journal_sequence": 2,
        "journal_checksum": "e" * 64,
    }
    assert state_value["latest"]["manifest"]["status"]["tuning_revision"] == 1
    assert state_value["latest"]["manifest"]["status"]["mirror_state"] == "degraded"


def test_idempotent_apply_replay_does_not_publish_a_duplicate_revision():
    adapter = _FakeConfigurationServer()
    published = []
    controller = ConfigurationRuntimeController(
        adapter=adapter,
        permission_gate=SimpleNamespace(
            mutating_permission=lambda **_kwargs: ConfigurationPermission(
                allowed=True, reasons=[]
            )
        ),
        revision_sink=published.append,
    )
    request = ConfigurationApplyRequest(
        edits=[ParameterEdit(node_id="controller", name="/control/gains/p", value=1.7)],
        request_id="revision-replay",
        expected_revision=0,
    )
    committed = controller.apply(request)
    replay = committed.model_copy(update={"idempotent_replay": True})
    adapter.apply = lambda _request: replay

    controller.apply(request)

    assert len(published) == 1


def test_successful_snapshot_mutation_requests_an_authoritative_state_patch():
    adapter = _FakeConfigurationServer()
    patches = []
    controller = ConfigurationRuntimeController(
        adapter=adapter,
        permission_gate=SimpleNamespace(
            mutating_permission=lambda **_kwargs: ConfigurationPermission(
                allowed=True, reasons=[]
            )
        ),
        state_sink=lambda: patches.append("configuration"),
    )

    response = controller.save_snapshot(SnapshotSaveRequest(label="operator"))

    assert response.ok is True
    assert patches == ["configuration"]


def test_mirror_acknowledgement_must_match_exact_authoritative_head():
    adapter = _FakeConfigurationServer()
    adapter.revision = 2
    controller = ConfigurationRuntimeController(
        adapter=adapter,
        permission_gate=SimpleNamespace(
            mutating_permission=lambda **_kwargs: ConfigurationPermission(
                allowed=True, reasons=[]
            )
        ),
    )
    assert controller.manifest().status.mirror_state == "degraded"
    acknowledgement = {
        "schema": "iii.configuration-mirror-ack/v1",
        "session_id": adapter.session_id,
        "revision": 2,
        "sequence": 4,
        "checksum": "e" * 64,
        "mirror_id": "f" * 64,
    }

    acknowledged = controller.acknowledge_mirror(acknowledgement)

    assert acknowledged.mirror_state == "current"
    assert acknowledged.mirror_ack_revision == 2
    with pytest.raises(RuntimeError, match="authoritative journal head"):
        controller.acknowledge_mirror({**acknowledgement, "sequence": 3})


def test_gc_mirror_state_and_ack_are_open_to_the_developer():
    adapter = _FakeConfigurationServer()
    adapter.revision = 1
    client = _client(adapter)
    state_response = client.get("/cli/configuration/state")
    acknowledgement = {
        "schema": "iii.configuration-mirror-ack/v1",
        "session_id": adapter.session_id,
        "revision": 1,
        "sequence": 2,
        "checksum": "e" * 64,
        "mirror_id": "f" * 64,
    }
    acknowledged = client.post(
        "/cli/configuration/mirror/ack",
        json=acknowledgement,
    )

    assert state_response.status_code == 200
    assert state_response.json()["manifest"]["status"]["mirror_state"] == "degraded"
    assert acknowledged.status_code == 200
    assert acknowledged.json()["status"]["mirror_state"] == "current"


def test_configuration_snapshot_operations_use_server_adapter():
    adapter = _FakeConfigurationServer()
    client = _client(adapter)
    headers = _headers(client)

    saved = client.post(
        "/configuration/snapshots/save",
        headers=headers,
        json={"label": "operator_tuned"},
    )
    loaded = _load(client, headers, "snapshots/tuned.yaml")
    defaulted = client.post(
        "/configuration/snapshots/default",
        headers=headers,
        json={"snapshot_id": "snapshots/tuned.yaml"},
    )
    listing = client.get("/configuration/snapshots", headers=headers)
    download = client.get(
        "/configuration/snapshots/snapshots/tuned.yaml/download", headers=headers
    )

    assert saved.json()["ok"] is True
    assert adapter.saved[0].label == "operator_tuned"
    assert loaded["ok"] is True
    assert adapter.loaded == ["snapshots/tuned.yaml"]
    assert defaulted.json()["ok"] is True
    assert adapter.defaults == ["snapshots/tuned.yaml"]
    assert any(
        row["snapshot_id"] == "snapshots/operator_tuned.yaml"
        for row in listing.json()["snapshots"]
    )
    assert download.json()["download_supported"] is True


def test_configuration_commands_cover_apply_list_and_download():
    adapter = _FakeConfigurationServer()
    client = _client(adapter)
    headers = _headers(client)

    applied = client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": "config-apply",
            "command_id": CommandId.CONFIGURATION_APPLY.value,
            "parameters": {
                "edits": [
                    {"node_id": "controller", "name": "/control/gains/i", "value": 0.4}
                ]
            },
        },
    )
    listed = client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": "config-list",
            "command_id": CommandId.CONFIGURATION_LIST_SNAPSHOTS.value,
        },
    )
    downloaded = client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": "config-download",
            "command_id": CommandId.CONFIGURATION_DOWNLOAD_SNAPSHOT.value,
            "parameters": {"snapshot_id": "tracked/default.yaml"},
        },
    )

    assert applied.json()["accepted"] is True
    assert adapter.applied[0].name == "/control/gains/i"
    assert listed.json()["accepted"] is True
    assert listed.json()["result"]["snapshots"]
    assert downloaded.json()["accepted"] is True
    assert (
        downloaded.json()["result"]["snapshot"]["content_type"] == "application/x-yaml"
    )


def _apply_edits(client, headers, request_id, *edits):
    return client.post(
        "/commands/actions/start",
        headers=headers,
        json={
            "request_id": request_id,
            "command_id": CommandId.CONFIGURATION_APPLY.value,
            "parameters": {
                "edits": [
                    {"node_id": "controller", "name": name, "value": value}
                    for name, value in edits
                ]
            },
        },
    ).json()


@pytest.mark.parametrize("activity", ["mission", "operation"])
def test_live_values_apply_during_a_mission_or_custom_operation(activity):
    """Runtime-editable values are tuned without ending the mission (field 2026-12-16)."""
    adapter = _FakeConfigurationServer()
    client = _client(
        adapter,
        mission_active=activity == "mission",
        operation_active=activity == "operation",
        # In flight, in III's mode: not Hold, not landed.
        vehicle_provider=_vehicle_provider(
            armed=True,
            in_air=True,
            mode="mission" if activity == "mission" else "custom_operation",
        ),
    )
    headers = _headers(client)

    parameters = _manifest_parameters(client, headers)
    assert parameters["/control/gains/p"]["apply_allowed"] is True, parameters["/control/gains/p"]["apply_rejection_reasons"]
    assert parameters["/control/static_frame"]["apply_allowed"] is False
    assert parameters["/control/immutable_name"]["apply_allowed"] is False

    applied = _apply_edits(client, headers, f"live-{activity}", ("/control/gains/p", 1.8))
    assert applied["accepted"] is True, applied
    assert [edit.name for edit in adapter.applied] == ["/control/gains/p"]


@pytest.mark.parametrize("activity", ["mission", "operation"])
def test_ground_only_writes_stay_refused_during_a_mission_or_custom_operation(activity):
    adapter = _FakeConfigurationServer()
    client = _client(
        adapter,
        mission_active=activity == "mission",
        operation_active=activity == "operation",
    )
    headers = _headers(client)
    reason = "Mission mode" if activity == "mission" else "custom operation action is active"

    boot_only = _apply_edits(client, headers, "boot-only", ("/control/static_frame", "map"))
    constant = _apply_edits(client, headers, "constant", ("/control/immutable_name", "beta"))
    mixed = _apply_edits(
        client, headers, "mixed", ("/control/gains/p", 1.8), ("/control/static_frame", "map")
    )
    save = client.post(
        "/configuration/snapshots/save", headers=headers, json={"label": "blocked"}
    ).json()

    for response in (boot_only, constant, mixed):
        assert response["accepted"] is False
        assert reason in response["rejection"]["message"]
    # A mixed batch writes nothing.
    assert adapter.applied == []
    assert save["ok"] is False and reason in save["message"]


def test_live_apply_outside_a_mission_still_needs_hold_or_landed():
    adapter = _FakeConfigurationServer()
    client = _client(
        adapter,
        vehicle_provider=_vehicle_provider(armed=True, in_air=True, mode="position"),
    )
    applied = _apply_edits(client, _headers(client), "flying", ("/control/gains/p", 1.8))
    assert applied["accepted"] is False
    assert "PX4 Hold" in applied["rejection"]["message"]
    assert adapter.applied == []


def _manifest_parameters(client, headers):
    manifest = client.get("/configuration/manifest", headers=headers).json()
    return {
        parameter["name"]: parameter
        for node in manifest["nodes"]
        for group in node["groups"]
        for parameter in group["parameters"]
    }


def test_configuration_permission_matrix_allows_live_only_in_hold_or_landed():
    hold_client = _client(
        _FakeConfigurationServer(),
        vehicle_provider=_vehicle_provider(armed=True, in_air=True, mode="hold"),
    )
    hold_parameters = _manifest_parameters(hold_client, _headers(hold_client))
    position_client = _client(
        _FakeConfigurationServer(),
        vehicle_provider=_vehicle_provider(armed=True, in_air=True, mode="position"),
    )
    position_parameters = _manifest_parameters(
        position_client, _headers(position_client)
    )

    assert hold_parameters["/control/gains/p"]["apply_allowed"] is True
    assert hold_parameters["/control/immutable_name"]["apply_allowed"] is False
    assert hold_parameters["/control/immutable_name"]["apply_rejection_reasons"] == [
        "constant parameters require the aircraft to be disarmed and landed"
    ]
    assert position_parameters["/control/gains/p"]["apply_allowed"] is False
    assert position_parameters["/control/gains/p"]["apply_rejection_reasons"] == [
        "live parameters require PX4 Hold or a disarmed and landed aircraft"
    ]


@pytest.mark.parametrize("profile", ["sim", "hil"])
@pytest.mark.parametrize("armed,in_air", [(True, True), (None, None)])
def test_virtual_configuration_permission_ignores_vehicle_state(profile, armed, in_air):
    client = _client(
        _FakeConfigurationServer(), profile=profile,
        vehicle_provider=_vehicle_provider(armed=armed, in_air=in_air, fresh=False),
    )
    parameters = _manifest_parameters(client, _headers(client))
    assert parameters["/control/gains/p"]["apply_allowed"] is True, parameters["/control/gains/p"]["apply_rejection_reasons"]
    assert parameters["/control/immutable_name"]["apply_allowed"] is True


@pytest.mark.parametrize(
    ("vehicle_provider", "expected_reason"),
    [
        (_vehicle_provider(fresh=False), "vehicle state is stale"),
        (_vehicle_provider(available=False), "vehicle state is unavailable"),
        (
            _vehicle_provider(armed=None, in_air=None),
            "vehicle armed/landed state is unknown",
        ),
    ],
)
def test_configuration_unknown_or_stale_vehicle_state_fails_closed(
    vehicle_provider, expected_reason
):
    adapter = _FakeConfigurationServer()
    client = _client(adapter, vehicle_provider=vehicle_provider)
    headers = _headers(client)

    response = _apply(
        client,
        headers,
        {
            "edits": [
                {"node_id": "controller", "name": "/control/gains/p", "value": 1.8}
            ]
        },
    )

    assert response["ok"] is False
    assert response["results"][0]["message"] == expected_reason
    assert adapter.applied == []


def test_constant_edit_is_persisted_pending_without_changing_active_value():
    adapter = _FakeConfigurationServer()
    client = _client(adapter)
    headers = _headers(client)

    response = _apply(
        client,
        headers,
        {
            "edits": [
                {
                    "node_id": "controller",
                    "name": "/control/immutable_name",
                    "value": "beta",
                }
            ]
        },
    )
    manifest = client.get("/configuration/manifest", headers=headers).json()
    parameter = _manifest_parameters(client, headers)["/control/immutable_name"]

    assert response["ok"] is True
    assert parameter["active_value"] == "alpha"
    assert parameter["persisted_value"] == "beta"
    assert manifest["status"]["pending_restart"] is True
    assert manifest["status"]["pending_constant_names"] == ["/control/immutable_name"]


class _StoppedConfigurationServer(UnavailableConfigurationServerAdapter):
    def manifest(self):
        raise ConfigurationServerUnavailable(
            "configuration server service unavailable: "
            "/configuration/configuration_server/get_parameter_yaml"
        )


def test_configuration_state_answers_503_while_the_server_is_unreachable():
    # 2026-11-30: polled while the runtime was stopped, the endpoint answered
    # 500 and the Runtime API logged a traceback.
    client = _client(_StoppedConfigurationServer())
    response = client.get("/cli/configuration/state", headers=_headers(client))
    assert response.status_code == 503
    assert "configuration server service unavailable" in response.json()["detail"]


def _apply_result(name, message, restart=RestartRequired.NONE):
    return ParameterApplyResult(
        node_id="controller", name=name, success=True, message=message, restart_required=restart
    )


def test_an_apply_answer_says_which_values_wait_for_their_node_because_none_runs():
    # The configuration server runs while the stack is stopped: a value no
    # running node declares is persisted and set on its node when it starts.
    not_running = "persisted; no running node declares it, so its node takes it when it starts"
    response = ConfigurationApplyResponse(
        ok=True,
        results=[
            _apply_result("/control/gains/p", "applied, read back, and persisted"),
            _apply_result("/control/gains/i", not_running),
            _apply_result("/control/mode", not_running),
            _apply_result("/control/dt", "persisted; boot-only ...", RestartRequired.RUNTIME),
        ],
    )

    assert configuration_module.apply_summary(response) == (
        "1 applied live; 2 saved and taken when their node starts (no running node declares "
        "/control/gains/i, /control/mode); 1 boot-only saved, pending until III restarts "
        "(/control/dt)"
    )
    assert configuration_module.apply_summary(ConfigurationApplyResponse(ok=True, results=[])) == (
        "nothing was changed"
    )

    adapter = _FakeConfigurationServer()
    adapter.apply = lambda request: response
    client = _client(adapter)
    answer = client.post(
        "/commands/actions/start",
        headers=_headers(client),
        json={
            "request_id": "config-apply-stopped",
            "command_id": CommandId.CONFIGURATION_APPLY.value,
            "parameters": {
                "edits": [{"node_id": "controller", "name": "/control/gains/i", "value": 0.4}]
            },
        },
    ).json()
    assert answer["accepted"] is True
    assert "saved and taken when their node starts" in answer["message"]


def test_the_runtime_recognizes_the_servers_not_running_message():
    configuration_tuning = pytest.importorskip("iii_drone_configuration.tuning")
    assert configuration_tuning.NOT_RUNNING_MESSAGE.startswith(
        configuration_module.NOT_RUNNING_RESULT_PREFIX
    )



def test_an_edit_is_keyed_by_its_parameter_name_not_the_attributed_node():
    # E7, workstation 2026-12-10: after a restart of the configuration server
    # the manifest briefly attributed parameters to other nodes, and an apply
    # keyed on the earlier attribution was refused ("not present in the
    # manifest"). The node is advisory; the name is the key.
    adapter = _FakeConfigurationServer()
    client = _client(adapter)
    headers = _headers(client)

    payload = _apply(
        client,
        headers,
        {"edits": [{"node_id": "an/earlier/attribution", "name": "/control/gains/p", "value": 1.7}]},
    )
    assert payload["ok"] is True
    assert payload["results"][0]["success"] is True
    assert payload["results"][0]["node_id"] == "an/earlier/attribution"

    unknown = _apply(
        client,
        headers,
        {"edits": [{"node_id": "controller", "name": "/control/no_such_parameter", "value": 1.0}]},
    )
    assert unknown["ok"] is False



def _session_json(pending: dict) -> str:
    return json.dumps(
        {
            "schema": "iii.configuration-session-status/v1",
            "session_id": None,
            "baseline_id": None,
            "target_id": "sim",
            "runtime_profile": "sim",
            "release_id": "a" * 64,
            "workspace_id": "workspace-test",
            "manifest_id": "b" * 64,
            "revision": 0,
            "wal_sequence": 0,
            "wal_checksum": None,
            "created_at": None,
            "updated_at": None,
            "active_values": {},
            "persisted_values": {},
            "pending_boot_values": pending,
            "divergent": False,
            "divergent_observations": {},
            "last_result": None,
        },
        sort_keys=True,
        separators=(",", ":"),
    )


def _adapter_reporting(monkeypatch, *, reported: dict, durable: dict):
    adapter = RosConfigurationServerAdapter(node=object())
    monkeypatch.setattr(
        adapter, "_load_yaml_service",
        lambda _type, name, _attr: (
            {"control": {"gain": {"type": "float", "value": 1.0, "constant": True}}}
            if name == "get_parameter_yaml" else {"/control/gain": ["/controller"]}
        ),
    )
    monkeypatch.setattr(adapter, "_current_files", lambda: ("tracked/default.yaml", "tracked/default.yaml"))
    monkeypatch.setattr(adapter, "list_snapshots", lambda: [])
    monkeypatch.setattr(
        adapter, "_call_service",
        lambda _type, name: {
            "request": object(),
            "call": lambda _request: (
                SimpleNamespace(pending_parameters_yaml=json.dumps(reported))
                if name == "get_pending_boot_parameters"
                else SimpleNamespace(success=True, message="", session_json=_session_json(durable))
            ),
        },
    )
    return adapter


def test_pending_in_the_manifest_is_the_servers_in_force_comparison(monkeypatch):
    # E5: the flight record (the server's feed), iii config status and the
    # cold-restart gate (both the manifest) read one comparison: the server's
    # pending values, durable ones and a boot-only value a running node holds
    # otherwise than the value in force. A node's other value used to make the
    # manifest fail ("disagree on durable state").
    adapter = _adapter_reporting(monkeypatch, reported={"/control/gain": 2.0}, durable={})
    manifest = adapter.manifest()
    assert manifest.status.pending_restart is True

    agreeing = _adapter_reporting(
        monkeypatch, reported={"/control/gain": 2.0}, durable={"/control/gain": 2.0})
    assert agreeing.manifest().status.pending_restart is True

    import pytest

    missing = _adapter_reporting(monkeypatch, reported={}, durable={"/control/gain": 2.0})
    with pytest.raises(RuntimeError, match="disagree on durable state"):
        missing.manifest()

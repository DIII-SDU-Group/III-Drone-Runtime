"""``POST /cli/configuration/sync-defaults``: ``iii config sync --mode defaults``.

The CLI on the runtime host writes the tracked default's values into the
living default set of the profile the configuration server runs. The write
goes through the server's durable batch (``sync_default_parameter_set``), as a
GUI Apply does: runtime-changeable values are applied live and read back,
boot-only values are persisted and stay pending until III restarts, the
replaced default is saved as ``snapshots/pre_sync_<UTC>.yaml`` and the default
set is selected, all in one transaction that is compensated on failure.

The vehicle gate is the user's requirement for this full write. On aircraft
profiles (``real``, ``opti_track``) PX4 must report the aircraft disarmed and
landed. ``force`` proceeds only when that state is unknown or cannot be read;
an aircraft reported armed or in flight is never overridden. Virtual profiles
(``sim``, ``hil``) fly a simulated PX4 and are not gated. A mission or custom
operation in progress refuses the write, as for every configuration write
other than a live Apply of runtime-editable values.

Arming is held by the configuration server itself around the sync, as
around every ground-only configuration write (owner
``configuration_server/sync_default_parameter_set/<n>``, arming audit D2).
The CLI's file write (no configuration server runs the profile) holds arming
through the generic lease hold, ``POST /cli/arming/hold`` (``arming_lease``),
when an arming authority runs.
"""

from __future__ import annotations

from dataclasses import dataclass
import uuid
from typing import Any, Callable

from fastapi import Body, FastAPI, HTTPException, status

from iii_drone_contracts import EventSource

from .configuration import ConfigurationRuntimeController
from .events import RuntimeEventLog
from .safety import VehicleSafetyState

COMMAND_ID = "configuration.sync_defaults"
REQUEST_SCHEMA = "iii.configuration-default-sync-request/v1"
VIRTUAL_PROFILES = frozenset({"sim", "hil"})


@dataclass(frozen=True)
class SyncRefusal:
    reason: str
    overridable: bool


def vehicle_refusal(state: VehicleSafetyState) -> SyncRefusal | None:
    """Why the aircraft is not provably disarmed; armed or flying is final."""

    if state.armed is True:
        return SyncRefusal("vehicle is armed", overridable=False)
    if state.in_air is True:
        return SyncRefusal("vehicle is in flight", overridable=False)
    if not state.known:
        return SyncRefusal(state.reason or "vehicle state unknown", overridable=True)
    if not state.fresh:
        return SyncRefusal(state.reason or "vehicle state stale", overridable=True)
    if state.degraded:
        return SyncRefusal(state.reason or "vehicle state degraded", overridable=True)
    if state.armed is not False or state.in_air is not False:
        return SyncRefusal("vehicle armed/landed state unknown", overridable=True)
    return None


def refusal(
    *,
    profile: str | None,
    vehicle: Callable[[], VehicleSafetyState],
    activity_reasons: list[str],
    force: bool,
) -> SyncRefusal | None:
    if activity_reasons:
        return SyncRefusal("; ".join(activity_reasons), overridable=False)
    if profile in VIRTUAL_PROFILES:
        return None
    found = vehicle_refusal(vehicle())
    if found is None or (force and found.overridable):
        return None
    return found


def _request_document(body: dict[str, Any]) -> dict[str, Any]:
    edits = body.get("edits")
    if (
        not isinstance(edits, list)
        or not edits
        or any(
            not isinstance(edit, dict)
            or set(edit) != {"name", "value"}
            or not isinstance(edit["name"], str)
            for edit in edits
        )
    ):
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail="edits must be a non-empty list of {name, value}",
        )
    revision = body.get("expected_revision")
    if isinstance(revision, bool) or not isinstance(revision, int) or revision < 0:
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail="expected_revision must be a non-negative integer",
        )
    sha256 = body.get("expected_default_sha256")
    sections = body.get("sections")
    if sha256 is not None and not isinstance(sha256, str):
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail="expected_default_sha256 must be null or a string",
        )
    if sections is not None and not isinstance(sections, dict):
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail="sections must be null or a mapping",
        )
    return {
        "schema": REQUEST_SCHEMA,
        "request_id": f"config-sync-{uuid.uuid4().hex}",
        "expected_revision": revision,
        "operator_id": "iii-config-sync",
        "edits": [{"name": edit["name"], "value": edit["value"]} for edit in edits],
        "expected_default_sha256": sha256,
        "sections": sections,
    }


def register_configuration_sync_route(
    app: FastAPI,
    *,
    controller: ConfigurationRuntimeController,
    profile: str | None,
    vehicle_state: Callable[[], VehicleSafetyState],
    event_log: RuntimeEventLog,
) -> None:
    @app.post("/cli/configuration/sync-defaults")
    def cli_configuration_sync_defaults(body: dict = Body(default_factory=dict)) -> dict:
        """Write values into the living default set through the configuration server.

        Body: ``{"runtime_profile", "edits": [{"name", "value"}],
        "expected_revision", "expected_default_sha256", "sections", "force"}``.
        ``runtime_profile`` must be the profile the server runs (409
        otherwise; another profile's living set is written as a file). The
        answer is ``{"accepted", "message", "overridable", "result"}``;
        ``result`` is the server's ``iii.configuration-default-sync-result/v1``
        (``ok``, ``status``, ``reason``, ``snapshot``, ``live``, ``pending``,
        ``not_running``, ``restored`` and the ``transaction``). 503 while the
        configuration server is not reachable.
        """

        body = body if isinstance(body, dict) else {}
        force = body.get("force") is True
        document = _request_document(body)
        request_id = document["request_id"]
        event_log.record_command_request(
            command_id=COMMAND_ID,
            request_id=request_id,
            source=EventSource.RUNTIME,
            client_label="remote-cli",
            mutating=True,
        )
        server_profile = controller.manifest().status.tuning_runtime_profile
        if body.get("runtime_profile") != server_profile:
            raise HTTPException(
                status_code=status.HTTP_409_CONFLICT,
                detail=(
                    f"the configuration server runs profile {server_profile}, "
                    f"not {body.get('runtime_profile')}"
                ),
            )
        found = refusal(
            profile=profile,
            vehicle=vehicle_state,
            activity_reasons=controller.permission_gate.activity_reasons(),
            force=force,
        )
        result: dict[str, Any] | None = None
        reason = found.reason if found is not None else None
        if found is None:
            # The configuration server holds arming around the write.
            result = controller.sync_default_parameter_set(document)
            if not result.get("ok"):
                reason = str(result.get("reason") or "the configuration server refused the sync")
        event_log.record_command_decision(
            command_id=COMMAND_ID,
            request_id=request_id,
            accepted=found is None and bool(result and result.get("ok")),
            reason=reason,
            source=EventSource.RUNTIME,
            client_label="remote-cli",
            mutating=True,
            details={
                "force": force,
                "edits": len(document["edits"]),
                "snapshot": (result or {}).get("snapshot"),
                "status": (result or {}).get("status"),
            },
        )
        return {
            "accepted": found is None,
            "message": found.reason if found is not None else None,
            "overridable": found.overridable if found is not None else None,
            "result": result,
        }

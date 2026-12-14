"""``POST /cli/arming/hold``: a lease hold at III's arming authority for the CLI.

Operations the Runtime API does not run itself hold arming through it
(arming audit D4): ``iii deploy dev``, ``iii deploy missions`` and ``iii host
provision`` from right after their vehicle gate until the restart of the
system daemon and the Runtime API (which ends it with the authority), and
``iii config sync``'s file write. Body::

    {"name": "deploy_dev", "reason": "...", "hold": true, "lease_s": 300}
    {"name": "deploy_dev", "reason": "...", "hold": true, "lease_s": 300, "owner": "<renew>"}
    {"owner": "<release>", "hold": false}

Answer: ``{"authority": bool, "held": bool, "owner": str | None, "lease_s",
"detail"}``. Each hold is an operation hold of its own
(``runtime_api/cli/<name>/<n>``), so two CLI commands never release each
other's hold; it ends at its lease (at most ``MAX_LEASE_S``) unless renewed,
so a CLI that dies never blocks arming for longer than that (D7). With the
authority unreachable (III down) nothing is held: ``held`` is false and
``detail`` says why, and the CLI reports it (nothing holds arming while III
is down, D5).
"""

from __future__ import annotations

import re
import uuid
from typing import Any

from fastapi import Body, FastAPI, HTTPException, status

from iii_drone_contracts import EventSource

from .arming_holds import CLI_HOLD_PREFIX, RuntimeArmingHolds
from .events import RuntimeEventLog

COMMAND_ID = "arming.cli_hold"
DEFAULT_LEASE_S = 60.0
MAX_LEASE_S = 900.0
_NAME = re.compile(r"[a-z][a-z0-9_]{0,47}")


def register_arming_hold_route(
    app: FastAPI,
    *,
    arming_holds: RuntimeArmingHolds,
    event_log: RuntimeEventLog | None = None,
) -> None:
    def record(accepted: bool, reason: str | None, details: dict[str, Any]) -> None:
        if event_log is None:
            return
        request_id = f"cli-{uuid.uuid4()}"
        event_log.record_command_request(
            command_id=COMMAND_ID, request_id=request_id, source=EventSource.RUNTIME,
            client_label="remote-cli", mutating=True,
        )
        event_log.record_command_decision(
            command_id=COMMAND_ID, request_id=request_id, accepted=accepted, reason=reason,
            source=EventSource.RUNTIME, client_label="remote-cli", mutating=True, details=details,
        )

    @app.post("/cli/arming/hold")
    def cli_arming_hold(body: dict = Body(default_factory=dict)) -> dict:
        body = body if isinstance(body, dict) else {}
        owner = body.get("owner")
        if owner is not None and (
            not isinstance(owner, str) or not owner.startswith(f"runtime_api/{CLI_HOLD_PREFIX}/")
        ):
            raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail="owner is not a CLI hold")
        if not body.get("hold"):
            if owner is None:
                raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail="owner is required to release")
            released = arming_holds.release_owner(owner)
            record(True, None, {"owner": owner, "released": released})
            return {"authority": arming_holds.authority() is not None, "held": False, "owner": owner,
                    "lease_s": 0.0, "detail": "released" if released else "not held (expired or never placed)"}
        name = body.get("name")
        reason = body.get("reason")
        if not isinstance(name, str) or not _NAME.fullmatch(name):
            raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST,
                                detail="name must be lower-case letters, digits and _")
        if not isinstance(reason, str) or not reason.strip():
            raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail="reason is required")
        reason = reason.strip()[:200]
        lease = body.get("lease_s", DEFAULT_LEASE_S)
        if isinstance(lease, bool) or not isinstance(lease, (int, float)) or lease <= 0:
            raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail="lease_s must be a positive number")
        lease = min(float(lease), MAX_LEASE_S)
        unreachable = arming_holds.unreachable()
        if unreachable is not None:
            if owner is not None:
                arming_holds.release_owner(owner)
            record(False, unreachable, {"name": name})
            return {"authority": False, "held": False, "owner": None, "lease_s": 0.0, "detail": unreachable}
        if owner is not None and arming_holds.renew(owner, reason, lease):
            return {"authority": True, "held": True, "owner": owner, "lease_s": lease, "detail": "renewed"}
        # New, or the one to renew is gone (expired, or the Runtime API restarted).
        owner = arming_holds.acquire(f"{CLI_HOLD_PREFIX}/{name}", reason, lease)
        record(True, None, {"owner": owner, "lease_s": lease, "reason": reason})
        return {"authority": True, "held": True, "owner": owner, "lease_s": lease, "detail": "held"}

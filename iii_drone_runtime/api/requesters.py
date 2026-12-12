"""Who asked the Runtime API (docs/flight-data.md "Requests").

Each HTTP request's requester is kept for the time the request runs
(``RequesterMiddleware``): the client's own identity from the
``X-III-Requester`` header (the III CLI and the MCP send their kind, user,
host, pid and command line; ``iii_drone_contracts.requester``) and the
client's network address (``X-Forwarded-For`` first: the GC proxy relays the
GUI). The Runtime API names it in each command decision it logs, in the
decision event the flight copies (``operator_command``), and passes it on to
the system daemon with the request id as the daemon's operation id, so the
Runtime API's line and the daemon's line join on that id.
"""

from __future__ import annotations

from contextvars import ContextVar
from typing import Any, Mapping

from iii_drone_contracts import requester as requester_info

_CURRENT: ContextVar[dict | None] = ContextVar("iii_runtime_requester", default=None)


def _header(headers: list[tuple[bytes, bytes]], name: str) -> str | None:
    wanted = name.lower().encode("latin-1")
    for key, value in headers:
        if key.lower() == wanted:
            return value.decode("latin-1")
    return None


def from_scope(scope: Mapping[str, Any]) -> dict:
    """The requester of an HTTP request: its header's claim and its address."""
    headers = list(scope.get("headers") or [])
    claimed = requester_info.decode(_header(headers, requester_info.HEADER)) or {}
    forwarded = (_header(headers, "x-forwarded-for") or "").split(",")[0].strip()
    client = scope.get("client")
    address = forwarded or (client[0] if client else None)
    found = dict(claimed)
    if address:
        found["address"] = address
    return found


class RequesterMiddleware:
    """ASGI middleware: the requester of the HTTP request being served (``current``)."""

    def __init__(self, app):
        self.app = app

    async def __call__(self, scope, receive, send):
        if scope.get("type") != "http":
            await self.app(scope, receive, send)
            return
        token = _CURRENT.set(from_scope(scope))
        try:
            await self.app(scope, receive, send)
        finally:
            _CURRENT.reset(token)


def current() -> dict | None:
    """The requester of the HTTP request being served (None outside a request)."""
    return _CURRENT.get()


def note_command(client_label: str | None, request_id: str | None) -> None:
    """The command the current HTTP request carries: its client label and request id."""
    found = _CURRENT.get()
    if found is None:
        return
    if client_label:
        found["client"] = client_label
    if request_id:
        found["request_id"] = request_id


def for_daemon() -> dict | None:
    """The requester the Runtime API's daemon client names: the current HTTP
    request's (None outside one: the client then names the Runtime API process)."""
    found = current()
    if found is None:
        return None
    return relayed(found.get("client"), found.get("request_id"))


def kind_of(client_label: str | None) -> str:
    """The client kind a client label names (``iii-gc-v2-browser``: the GUI)."""
    label = (client_label or "").lower()
    if "mcp" in label:
        return "mcp"
    if "cli" in label or "sync" in label:
        return "cli"
    if label.startswith("iii-gc") or "browser" in label:
        return "gui"
    return "unknown"


def relayed(client_label: str | None = None, request_id: str | None = None) -> dict:
    """The requester the Runtime API names to the daemon for the current request."""
    found = dict(current() or {})
    client_label = client_label or found.get("client")
    request_id = request_id or found.get("request_id")
    address = found.get("address")
    if found.get("kind") in (None, "", "unknown"):
        found["kind"] = kind_of(client_label)
        if found["kind"] == "unknown" and not found.get("pid"):
            found["kind"] = "runtime_api"
    found["via"] = "runtime_api"
    if client_label:
        found["client"] = client_label
    if address:
        found["address"] = address
    if request_id:
        found["request_id"] = request_id
    return requester_info.sanitize(found) or {"kind": "unknown", "via": "runtime_api"}


def describe(requester: Mapping[str, Any] | None) -> str:
    return requester_info.describe(requester)

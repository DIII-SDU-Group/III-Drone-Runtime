"""A reachable arming authority for API tests (``RuntimeArmingHolds`` with a fake client)."""

from __future__ import annotations

from types import SimpleNamespace

from iii_drone_runtime.api.arming_holds import RuntimeArmingHolds


class FakeFuture:
    def __init__(self, response):
        self.response = response

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self.response


class FakeHoldClient:
    """The authority's hold service: every request accepted and recorded."""

    def __init__(self, ready=True):
        self.ready = ready
        self.requests = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append((request.op, request.owner, request.reason, request.ttl_s))
        return FakeFuture(SimpleNamespace(accepted=True, message=""))


class _Request:
    pass


class Clock:
    def __init__(self, now=100.0):
        self.now = now

    def __call__(self):
        return self.now


def authority_status(owners=(), *, registered=True):
    """An ``ArmingAuthorityStatus`` message listing these (owner, reason) holds."""
    return SimpleNamespace(
        px4_registered=registered,
        px4_detail="registered with PX4",
        arming_denied=bool(owners),
        holds=[SimpleNamespace(owner=owner, reason=reason, reported_to_px4=True, expires_in_s=8.0)
               for owner, reason in owners],
    )


def arming_holds(*, reachable=True, clock=None, client=None) -> RuntimeArmingHolds:
    """The Runtime's hold client; ``reachable``: the authority reports and its service is ready."""
    clock = clock or Clock()
    client = client or FakeHoldClient(ready=reachable)
    holds = RuntimeArmingHolds(node_provider=lambda: object(), clock=clock, client_factory=lambda node: client)
    holds._request_type = _Request
    if reachable:
        holds.handle_status(authority_status())
    holds.fake_client = client
    holds.fake_clock = clock
    return holds

"""The Runtime API's holds at III's arming authority.

III has one arming authority (``arming_authority``, a boot entity of the
system daemon; docs/runtime-launch-and-node-graph.md, "Arming authority"): it
registers one PX4 external arming check and has PX4 deny arming, for RC and
QGroundControl too, while any hold is active. Owners place a hold with
``/arming_authority/hold`` (``iii_drone_interfaces/srv/SetArmingHold``) and
keep it by holding again before its ttl ends; ``/arming_authority/status``
(reliable, transient local, about once a second) lists the active holds and
the PX4 registration.

The Runtime's holds (owner ``runtime_api/<name>``):

- the pre-arm gates (``FlightCommandGate.arming_hold_reasons``): the onboard
  clock not settled, Custom Operation still selected from the last flight.
  ``set_gate_holds`` makes the wanted gate holds exactly the given ones,
  once a second; the Runtime keeps refusing its own (GUI, ``iii``) arming
  with the same text;
- ``holding(name, reason)`` around a PX4 parameter baseline write and a
  configuration write.

Requests never wait: they are sent on the Runtime's ROS executor and refreshed
every ``REFRESH_S`` (ttl ``DEFAULT_TTL_S``, so a dead Runtime API blocks
arming for at most that long). ``other_holds()`` lists the holds of the other
owners (the system daemon's PX4 log download, ...) for the arming
permission's reasons.
"""

from __future__ import annotations

from contextlib import contextmanager
import logging
import threading
import time
from typing import Any, Callable, Iterator

HOLD_SERVICE = "/arming_authority/hold"
STATUS_TOPIC = "/arming_authority/status"
OWNER_PREFIX = "runtime_api"
DEFAULT_TTL_S = 10.0
REFRESH_S = 3.0
STATUS_STALE_S = 3.5
OP_HOLD = 0
OP_RELEASE = 1

# The pre-arm gates' hold names (FlightCommandGate.arming_hold_reasons).
CUSTOM_OPERATION_SELECTED = "custom_operation_selected"
CLOCK_NOT_SETTLED = "clock_not_settled"
GATE_HOLDS = (CUSTOM_OPERATION_SELECTED, CLOCK_NOT_SETTLED)
PX4_PARAMETER_BASELINE = "px4_parameter_baseline"
CONFIGURATION_WRITE = "configuration_write"

LOGGER = logging.getLogger("iii_drone_runtime.arming_holds")


class RuntimeArmingHolds:
    """The Runtime's wanted holds, sent over its ROS node."""

    def __init__(
        self,
        *,
        node_provider: Callable[[], Any],
        clock: Callable[[], float] = time.monotonic,
        ttl_s: float = DEFAULT_TTL_S,
        refresh_s: float = REFRESH_S,
        client_factory: Callable[[Any], Any] | None = None,
    ):
        self._node_provider = node_provider
        self._clock = clock
        self._ttl = ttl_s
        self._refresh = refresh_s
        self._client_factory = client_factory
        self._client: Any = None
        self._client_node: Any = None
        self._request_type: Any = None
        self._lock = threading.Lock()
        # owner -> [reason, sent_at | None]
        self._wanted: dict[str, list[Any]] = {}
        self._releases: list[str] = []
        self._status: dict | None = None
        self._status_at: float | None = None
        self._last_refusal: str | None = None

    @staticmethod
    def owner(name: str) -> str:
        return f"{OWNER_PREFIX}/{name}"

    # -- the authority's status ----------------------------------------------------

    def subscribe(self, node: Any) -> Any:
        try:
            from iii_drone_interfaces.msg import ArmingAuthorityStatus
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        except Exception as exc:
            LOGGER.warning("arming authority status unavailable: %s", exc)
            return None
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        return node.create_subscription(ArmingAuthorityStatus, STATUS_TOPIC, self.handle_status, qos)

    def handle_status(self, message: Any) -> None:
        status = {
            "px4_registered": bool(message.px4_registered),
            "px4_detail": str(message.px4_detail),
            "arming_denied": bool(message.arming_denied),
            "holds": [
                {
                    "owner": str(hold.owner),
                    "reason": str(hold.reason),
                    "reported_to_px4": bool(hold.reported_to_px4),
                    "expires_in_s": float(hold.expires_in_s),
                }
                for hold in message.holds
            ],
        }
        now = self._clock()
        with self._lock:
            self._status, self._status_at = status, now
            listed = {hold["owner"] for hold in status["holds"]}
            for owner, wanted in self._wanted.items():
                # Lost by the authority (it restarted): send again at once.
                if wanted[1] is not None and now - wanted[1] > 1.5 and owner not in listed:
                    wanted[1] = None

    def authority(self) -> dict | None:
        """The authority's last status while fresh (``status_age_s`` added), else None."""
        with self._lock:
            status, at = self._status, self._status_at
        if status is None or at is None:
            return None
        age = self._clock() - at
        if age > STATUS_STALE_S:
            return None
        return {**status, "status_age_s": round(age, 1)}

    def other_holds(self) -> list[str]:
        """The other owners' active holds: 'arming held by <owner>: <reason>'."""
        authority = self.authority()
        if authority is None:
            return []
        prefix = f"{OWNER_PREFIX}/"
        return [
            f"arming held by {hold['owner']}: {hold['reason']}"
            for hold in authority["holds"]
            if not hold["owner"].startswith(prefix)
        ]

    # -- the wanted holds --------------------------------------------------------------

    def hold(self, name: str, reason: str) -> None:
        owner = self.owner(name)
        with self._lock:
            wanted = self._wanted.get(owner)
            if wanted is None or wanted[0] != reason:
                self._wanted[owner] = [reason, None]
            if owner in self._releases:
                self._releases.remove(owner)
        self.send_due()

    def release(self, name: str) -> None:
        owner = self.owner(name)
        with self._lock:
            if self._wanted.pop(owner, None) is None:
                return
            if owner not in self._releases:
                self._releases.append(owner)
        self.send_due()

    def set_gate_holds(self, reasons: dict[str, str]) -> None:
        """The pre-arm gates' holds are exactly ``reasons`` (name -> reason)."""
        for name in GATE_HOLDS:
            if name in reasons:
                self.hold(name, reasons[name])
            else:
                self.release(name)

    @contextmanager
    def holding(self, name: str, reason: str) -> Iterator[None]:
        """Hold arming while the block runs (never waits for the authority)."""
        try:
            self.hold(name, reason)
        except Exception as exc:  # a hold never stops the operation
            LOGGER.warning("holding arming for %s failed: %s", name, exc)
        try:
            yield
        finally:
            try:
                self.release(name)
            except Exception as exc:
                LOGGER.warning("releasing the arming hold %s failed: %s", name, exc)

    def wanted(self) -> dict[str, str]:
        with self._lock:
            return {owner: wanted[0] for owner, wanted in self._wanted.items()}

    # -- sending ---------------------------------------------------------------------------

    def _ensure_client(self) -> Any:
        node = self._node_provider()
        if node is None:
            return None
        if self._client is not None and self._client_node is node:
            return self._client
        try:
            if self._client_factory is not None:
                self._client = self._client_factory(node)
            else:
                from iii_drone_interfaces.srv import SetArmingHold
                from ..ros_services import create_reentrant_client

                self._request_type = SetArmingHold.Request
                self._client = create_reentrant_client(node, SetArmingHold, HOLD_SERVICE)
            self._client_node = node
        except Exception as exc:
            LOGGER.warning("arming hold client unavailable: %s", exc)
            self._client = None
        return self._client

    def _request(self, op: int, owner: str, reason: str) -> Any:
        if self._request_type is None:
            from iii_drone_interfaces.srv import SetArmingHold

            self._request_type = SetArmingHold.Request
        request = self._request_type()
        request.op = op
        request.owner = owner
        request.reason = reason
        request.ttl_s = float(self._ttl) if op == OP_HOLD else 0.0
        return request

    def send_due(self) -> None:
        """Send what is due now: releases, new holds and refreshes. Never waits."""
        client = self._ensure_client()
        if client is None or not client.service_is_ready():
            return
        now = self._clock()
        with self._lock:
            releases, self._releases = self._releases, []
            holds = []
            for owner, wanted in self._wanted.items():
                if wanted[1] is None or now - wanted[1] >= self._refresh:
                    wanted[1] = now
                    holds.append((owner, wanted[0]))
        for owner in releases:
            self._call(client, self._request(OP_RELEASE, owner, ""))
        for owner, reason in holds:
            self._call(client, self._request(OP_HOLD, owner, reason))

    def _call(self, client: Any, request: Any) -> None:
        future = client.call_async(request)

        def done(completed: Any, owner: str = request.owner) -> None:
            try:
                response = completed.result()
            except Exception as exc:
                self._last_refusal = f"{owner}: {exc}"
                return
            if response is not None and not response.accepted:
                self._last_refusal = f"{owner}: {response.message}"
                LOGGER.warning("the arming authority refused %s: %s", owner, response.message)

        if hasattr(future, "add_done_callback"):
            future.add_done_callback(done)

    def state(self) -> dict:
        return {
            "wanted": self.wanted(),
            "authority": self.authority(),
            "last_refusal": self._last_refusal,
        }

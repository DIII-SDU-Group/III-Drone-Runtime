"""The Runtime API's holds at III's arming authority.

III has one arming authority (``arming_authority``, a boot entity of the
system daemon; docs/runtime-launch-and-node-graph.md, "Arming authority"): it
registers one PX4 external arming check and has PX4 deny arming, for RC and
QGroundControl too, while any hold is active. Owners place a hold with
``/arming_authority/hold`` (``iii_drone_interfaces/srv/SetArmingHold``) and
keep it by holding again before its ttl ends; ``/arming_authority/status``
(reliable, transient local, about once a second) lists the active holds and
the PX4 registration.

The Runtime's holds:

- the pre-arm gates (``FlightCommandGate.arming_hold_reasons``; condition
  holds, owner ``runtime_api/<name>``): the onboard clock not settled,
  Custom Operation still selected from the last flight. ``set_gate_holds``
  makes the wanted gate holds exactly the given ones, once a second; the
  Runtime keeps refusing its own (GUI, ``iii``) arming with the same text;
- operation holds (``acquire``/``release_owner``, or ``holding(...)``), each
  with its own owner ``runtime_api/<name>/<n>`` so overlapping operations
  never release each other's hold, ending at the operation's timeout (it is
  released and logged then, arming audit D7): the PX4 parameter baseline
  write, the parameter cold restart, the OptiTrack calibration and the CLI's
  lease holds (``POST /cli/arming/hold``: deploy, provision, ``iii config
  sync``'s file write).

Requests never wait: they are sent on the Runtime's ROS executor and refreshed
every ``REFRESH_S`` (ttl ``DEFAULT_TTL_S``, so a dead Runtime API blocks
arming for at most that long). ``other_holds()`` lists the active holds other
than the gate holds (the daemon's, the configuration server's, the Runtime's
own operations) for the arming permission's reasons.

An unreachable authority (no fresh status, or its hold service not ready) is
never silent: ``unreachable()`` says why, ``state()`` carries it, a WARN is
logged while wanted holds cannot be sent (and once when they can again), and
``holding(..., required=True)`` refuses to start the operation
(``ArmingHoldUnavailable``) instead of running it unheld.
"""

from __future__ import annotations

from contextlib import contextmanager
import itertools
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
PARAMETER_COLD_RESTART = "parameter_cold_restart"
OPTI_TRACK_CALIBRATION = "opti_track_calibration"
# The CLI's lease holds (POST /cli/arming/hold): runtime_api/cli/<name>/<n>.
CLI_HOLD_PREFIX = "cli"


class ArmingHoldUnavailable(RuntimeError):
    """An operation that must hold arming could not: the authority is unreachable."""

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
        # owner -> [reason, sent_at | None, deadline | None]
        self._wanted: dict[str, list[Any]] = {}
        self._releases: list[str] = []
        self._status: dict | None = None
        self._status_at: float | None = None
        self._last_refusal: str | None = None
        self._sequence = itertools.count(1)
        # Since when wanted holds could not be sent (None: they could), for the WARN.
        self._unsent_since: float | None = None
        self._unsent_detail: str | None = None
        # Per owner the last refusal or call failure that was logged (each
        # logged once, and the acceptance after one once).
        self._reported_refusal: dict[str, str] = {}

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
        """The active holds other than the gate holds: 'arming held by <owner>: <reason>'.

        The gate holds carry the flight gate's own text already; every other
        hold, the Runtime's own operation holds included, is listed.
        """
        authority = self.authority()
        if authority is None:
            return []
        gates = {self.owner(name) for name in GATE_HOLDS}
        return [
            f"arming held by {hold['owner']}: {hold['reason']}"
            for hold in authority["holds"]
            if hold["owner"] not in gates
        ]

    def unreachable(self) -> str | None:
        """None while holds reach the authority, else why not."""
        if self._node_provider() is None:
            return "the Runtime API's ROS node is not running"
        with self._lock:
            status_at = self._status_at
        if status_at is None:
            return "III's arming authority has not reported (it runs while III is booted)"
        age = self._clock() - status_at
        if age > STATUS_STALE_S:
            return f"III's arming authority has not reported for {age:.0f} s"
        client = self._ensure_client()
        if client is None:
            return "the arming hold client is unavailable"
        if not client.service_is_ready():
            return "III's arming authority's hold service is not available"
        return None

    # -- the wanted holds --------------------------------------------------------------

    def hold(self, name: str, reason: str) -> None:
        owner = self.owner(name)
        with self._lock:
            wanted = self._wanted.get(owner)
            if wanted is None or wanted[0] != reason:
                self._wanted[owner] = [reason, None, None]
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

    def acquire(self, name: str, reason: str, timeout_s: float) -> str:
        """An operation hold with its own owner, ending at ``timeout_s``; returns the owner."""
        with self._lock:
            owner = f"{self.owner(name)}/{next(self._sequence)}"
            self._wanted[owner] = [reason, None, self._clock() + max(0.0, float(timeout_s))]
        self.send_due()
        return owner

    def renew(self, owner: str, reason: str, timeout_s: float) -> bool:
        """Extend an operation hold to ``timeout_s`` from now (False: no such hold)."""
        with self._lock:
            wanted = self._wanted.get(owner)
            if wanted is None or wanted[2] is None:
                return False
            if wanted[0] != reason:
                wanted[0], wanted[1] = reason, None
            wanted[2] = self._clock() + max(0.0, float(timeout_s))
        self.send_due()
        return True

    def release_owner(self, owner: str) -> bool:
        """End an operation hold (its owner from ``acquire``)."""
        with self._lock:
            if self._wanted.pop(owner, None) is None:
                return False
            if owner not in self._releases:
                self._releases.append(owner)
        self.send_due()
        return True

    def set_gate_holds(self, reasons: dict[str, str]) -> None:
        """The pre-arm gates' holds are exactly ``reasons`` (name -> reason)."""
        for name in GATE_HOLDS:
            if name in reasons:
                self.hold(name, reasons[name])
            else:
                self.release(name)

    @contextmanager
    def holding(self, name: str, reason: str, *, timeout_s: float, required: bool = False) -> Iterator[str]:
        """Hold arming while the block runs (an operation hold; never waits for the authority).

        ``required``: refuse (``ArmingHoldUnavailable``) before the block runs
        when the authority is unreachable, instead of running it unheld.
        Otherwise an unreachable authority is logged (WARN) and the block runs.
        """
        unreachable = self.unreachable()
        if unreachable is not None:
            if required:
                raise ArmingHoldUnavailable(
                    f"arming cannot be held for {reason}: {unreachable}; nothing was changed "
                    "(boot III, 'iii system boot', and try again)"
                )
            LOGGER.warning("%s runs without an arming hold: %s", reason, unreachable)
        owner = self.acquire(name, reason, timeout_s)
        try:
            yield owner
        finally:
            try:
                self.release_owner(owner)
            except Exception as exc:
                LOGGER.warning("releasing the arming hold %s failed: %s", owner, exc)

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

    def _expire(self, now: float) -> None:
        """Operation holds past their timeout end (D7): released and logged."""
        expired = []
        with self._lock:
            for owner, wanted in list(self._wanted.items()):
                if wanted[2] is not None and now >= wanted[2]:
                    del self._wanted[owner]
                    expired.append((owner, wanted[0]))
                    if owner not in self._releases:
                        self._releases.append(owner)
        for owner, reason in expired:
            LOGGER.warning(
                "the arming hold %s (%s) ended at its operation's timeout while the operation still ran; "
                "arming is no longer held for it", owner, reason,
            )

    def _note_unsent(self, detail: str | None) -> None:
        """WARN once when wanted holds cannot be sent; INFO once when they can again."""
        now = self._clock()
        if detail is not None:
            with self._lock:
                wanted = sorted(self._wanted)
            if wanted and self._unsent_since is None:
                self._unsent_since, self._unsent_detail = now, detail
                # The safety finding of the logging audit (R6): pre-arm gate
                # holds that do not reach PX4 were silent.
                LOGGER.warning(
                    "III's arming authority %s is unreachable (%s): %d wanted hold(s) not sent, arming is NOT "
                    "held for %s; PX4 does not deny arming for them; sent once it is back",
                    HOLD_SERVICE, detail, len(wanted), ", ".join(wanted),
                )
            return
        if self._unsent_since is not None:
            with self._lock:
                count = len(self._wanted)
            LOGGER.info(
                "III's arming authority is reachable again after %.0f s: sending %d hold(s)",
                now - self._unsent_since, count,
            )
            self._unsent_since = self._unsent_detail = None

    def send_due(self) -> None:
        """Send what is due now: releases, new holds and refreshes. Never waits."""
        self._expire(self._clock())
        client = self._ensure_client()
        if client is None or not client.service_is_ready():
            self._note_unsent(
                "the arming hold client is unavailable" if client is None
                else "its hold service is not available"
            )
            return
        self._note_unsent(None)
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

    def _report_outcome(self, owner: str, failure: str | None, kind: str) -> None:
        """Log a refusal or call failure once per (owner, text), and the recovery once."""
        with self._lock:
            previous = self._reported_refusal.get(owner)
            if failure is None:
                if previous is None:
                    return
                del self._reported_refusal[owner]
            else:
                key = f"{kind}: {failure}"
                if previous == key:
                    return
                self._reported_refusal[owner] = key
        if failure is None:
            LOGGER.info("the arming authority accepted %s again", owner)
        elif kind == "refused":
            LOGGER.warning("the arming authority refused %s: %s", owner, failure)
        else:
            LOGGER.warning("arming hold call for %s failed: %s", owner, failure)

    def _call(self, client: Any, request: Any) -> None:
        future = client.call_async(request)

        def done(completed: Any, owner: str = request.owner) -> None:
            try:
                response = completed.result()
            except Exception as exc:
                self._last_refusal = f"{owner}: {exc}"
                self._report_outcome(owner, str(exc), "call")
                return
            if response is not None and not response.accepted:
                self._last_refusal = f"{owner}: {response.message}"
                self._report_outcome(owner, str(response.message), "refused")
            elif response is not None:
                self._report_outcome(owner, None, "accepted")

        if hasattr(future, "add_done_callback"):
            future.add_done_callback(done)

    def state(self) -> dict:
        unreachable = self.unreachable()
        return {
            "wanted": self.wanted(),
            "authority": self.authority(),
            "last_refusal": self._last_refusal,
            "reachable": unreachable is None,
            "unreachable": unreachable,
            # Wanted holds that could not be sent, and since when (monotonic age).
            "unsent_for_s": (
                None if self._unsent_since is None else round(self._clock() - self._unsent_since, 1)
            ),
        }

"""Persistent MAVSDK-backed PX4 command transport.

The Runtime API is a client of the PX4 link: ``mavsdk_server`` runs as its own
unit (``iii-px4-link.service``) on the profile's MAVLink endpoint and serves
gRPC on ``127.0.0.1:50051`` (``III_PX4_LINK_GRPC_PORT``). It keeps running
through Runtime API and system daemon restarts; the daemon is its other
client (flight data, PX4 clock, PX4 log downloads). The Runtime API uses it for
flight commands, the GUI's telemetry and PX4 parameters, and never starts a
``mavsdk_server`` of its own.

No ``core.connection_state()`` subscription: mavsdk_server never drops one
(not even after its client is gone; its handler thread stays blocked for the
server's lifetime) and calls every one it ever had at each new subscription
and at each PX4 discovery or heartbeat timeout. One per System, and one per
connection attempt while PX4 was away (an attempt timed out every 12 s and
built a fresh System), made that fan-out grow for the server's lifetime: the
"User callback queue slow" bursts and the queue overflows (at 100 the server
drops callbacks, command results included) of the 2026-12-11/12 soaks, and
thousands of leaked server threads on a link left up for days. PX4's liveness
is its heartbeat instead: ``telemetry.armed()`` streams once per heartbeat,
and no sample for ``HEARTBEAT_TIMEOUT_S`` (the server's own 3 s) marks the
transport degraded until the next one (iii_drone_supervision
``flight_data.mavsdk_streams``, shared with the system daemon). One System
lives until its gRPC streams end (the server went away), whatever PX4 does.

Each MAVSDK command call waits at most ``PX4_CALL_TIMEOUT_SECONDS`` for its
result: a result the server dropped would otherwise hold the call forever.
"""

from __future__ import annotations

import asyncio
from collections.abc import Awaitable, Callable, Iterable
from dataclasses import dataclass
from datetime import datetime, timezone
import inspect
import logging
import math
import os
import threading
from typing import Any
import warnings

from iii_drone_contracts import (
    ActionStartResponse,
    CommandId,
    CommandRejection,
    CommandRequest,
    ErrorCode,
    EventSource,
    HandlerPermission,
    SourceAvailability,
    VehicleDomainState,
)

from .dispatch import DispatchRegistry
from .events import RuntimeEventLog

from iii_drone_supervision.flight_data.mavsdk_streams import (
    HEARTBEAT_STREAM,
    HEARTBEAT_TIMEOUT_S,
    StreamMonitor,
)

LOGGER = logging.getLogger("iii_drone_runtime.px4_link")
# ROS's launch, when imported in the same process, makes new loggers
# non-propagating; this one reaches the configured root handler regardless.
LOGGER.propagate = True
CLIENT_NAME = "runtime_api"
# A MAVSDK command's result (arm, takeoff, land, hold, reboot, a parameter
# read or write): MAVSDK answers within a few seconds (its retries included).
PX4_CALL_TIMEOUT_SECONDS = 15.0
# The MAVSDK stream behind each status field the adapter follows.
_STREAM_NAMES = {"armed": HEARTBEAT_STREAM, "arming_checks_passed": "health"}


_DEFAULT_CONNECTION_TIMEOUT_SECONDS = 12.0
# PX4 sends its whole parameter list (about 1200) on request.
_ALL_PARAMETERS_TIMEOUT_SECONDS = 60.0
PX4_LINK_GRPC_HOST = "127.0.0.1"
PX4_LINK_GRPC_PORT = 50051
PX4_LINK_GRPC_PORT_ENVIRONMENT = "III_PX4_LINK_GRPC_PORT"


def px4_link_endpoint(environ: dict[str, str] | None = None) -> str:
    """The PX4 link's gRPC address, ``127.0.0.1:<III_PX4_LINK_GRPC_PORT>``."""
    source = os.environ if environ is None else environ
    raw = (source.get(PX4_LINK_GRPC_PORT_ENVIRONMENT) or "").strip()
    port = PX4_LINK_GRPC_PORT
    if raw:
        try:
            port = int(raw)
        except ValueError as exc:
            raise ValueError(f"{PX4_LINK_GRPC_PORT_ENVIRONMENT} must be a port number, not {raw!r}") from exc
        if not 1 <= port <= 65535:
            raise ValueError(f"{PX4_LINK_GRPC_PORT_ENVIRONMENT} must be in [1, 65535]")
    return f"{PX4_LINK_GRPC_HOST}:{port}"


PX4_LINK_MAVLINK_ENVIRONMENT = ("III_PX4_LINK_ENDPOINT", "III_RUNTIME_API_PX4_MAVLINK_ENDPOINT")
PX4_LINK_DEFAULT_MAVLINK_ENDPOINT = "udpin://0.0.0.0:14540"


def px4_link_mavlink_endpoint(environ: dict[str, str] | None = None) -> str:
    """The MAVLink endpoint the PX4 link serves (as ``scripts/px4_link/run_px4_link.sh`` picks it)."""
    source = os.environ if environ is None else environ
    for name in PX4_LINK_MAVLINK_ENVIRONMENT:
        value = (source.get(name) or "").strip()
        if value:
            return value
    return PX4_LINK_DEFAULT_MAVLINK_ENDPOINT


def _split_endpoint(endpoint: str) -> tuple[str, int]:
    text = endpoint.strip()
    for prefix in ("grpc://", "http://"):
        if text.startswith(prefix):
            text = text[len(prefix):]
    host, separator, port = text.rpartition(":")
    if not separator or not host:
        return text or PX4_LINK_GRPC_HOST, PX4_LINK_GRPC_PORT
    return host, int(port)


def _utc_now() -> datetime:
    return datetime.now(timezone.utc)


@dataclass(frozen=True)
class Px4CommandTelemetry:
    armed: bool | None = None
    flight_mode: str | None = None
    nav_state: str | None = None
    in_air: bool | None = None
    arming_checks_passed: bool | None = None


@dataclass(frozen=True)
class Px4CommandTransportStatus:
    enabled: bool
    endpoint: str
    connected: bool
    source_availability: str
    degraded_reason: str | None = None
    last_heartbeat_at: datetime | None = None
    last_update_at: datetime | None = None
    armed: bool | None = None
    flight_mode: str | None = None
    nav_state: str | None = None
    in_air: bool | None = None
    arming_checks_passed: bool | None = None
    reconnect_attempts: int = 0
    last_error: str | None = None
    # The PX4 link's MAVLink endpoint (``endpoint`` is its gRPC address);
    # flight drivers check it to prove which PX4 this runtime commands.
    mavlink_endpoint: str | None = None

    @property
    def command_available(self) -> bool:
        return self.enabled and self.connected and self.degraded_reason is None

    def as_dict(self) -> dict[str, Any]:
        return {
            "enabled": self.enabled,
            "endpoint": self.endpoint,
            "mavlink_endpoint": self.mavlink_endpoint,
            "connected": self.connected,
            "source_availability": self.source_availability,
            "degraded_reason": self.degraded_reason,
            "last_heartbeat_at": self.last_heartbeat_at.isoformat() if self.last_heartbeat_at else None,
            "last_update_at": self.last_update_at.isoformat() if self.last_update_at else None,
            "armed": self.armed,
            "flight_mode": self.flight_mode,
            "nav_state": self.nav_state,
            "in_air": self.in_air,
            "arming_checks_passed": self.arming_checks_passed,
            "reconnect_attempts": self.reconnect_attempts,
            "last_error": self.last_error,
            "command_available": self.command_available,
        }

    def as_vehicle_state(self) -> VehicleDomainState:
        freshness = "fresh" if self.command_available else "unknown"
        if self.enabled and self.last_update_at and self.degraded_reason:
            freshness = "stale"
        return VehicleDomainState(
            source_label="mavsdk",
            source_timestamp=self.last_update_at,
            freshness=freshness,
            source_availability=self.source_availability,
            degraded_reason=self.degraded_reason,
            latest={"command_transport": self.as_dict()},
            armed=self.armed,
            in_air=self.in_air,
            nav_state=self.nav_state,
            flight_mode=self.flight_mode,
            arming_checks_passed=self.arming_checks_passed,
        )


MavsdkSystemFactory = Callable[[str], Awaitable[Any] | Any]


class MavsdkSystemFactoryUnavailable(RuntimeError):
    pass


async def default_mavsdk_system_factory(endpoint: str) -> Any:
    """A MAVSDK System on the shared PX4 link's ``mavsdk_server``.

    ``endpoint`` is the server's gRPC ``host:port``. With a server address
    MAVSDK starts no ``mavsdk_server`` of its own; ``connect()`` only opens
    the gRPC channel. The link's system and component ids are the unit's.
    """
    try:
        with warnings.catch_warnings():
            # mavsdk 3.x announces its rename to mavsdk-grpc (5 lines at
            # every start); the API used here is unchanged.
            warnings.filterwarnings("ignore", category=FutureWarning, message=".*mavsdk.*")
            from mavsdk import System
    except ImportError as exc:
        raise MavsdkSystemFactoryUnavailable("mavsdk Python package is not installed") from exc

    host, port = _split_endpoint(endpoint)
    system = System(mavsdk_server_address=host, port=port)
    await system.connect()
    return system


async def _close_stream(stream: Any) -> None:
    """Close an async-generator stream at once (its gRPC call is cancelled now,
    not whenever the abandoned generator is collected)."""
    aclose = getattr(stream, "aclose", None)
    if callable(aclose):
        try:
            await aclose()
        except Exception:  # silent: the stream is being dropped; its failure is the caller's
            pass


async def _close_mavsdk_system(system: Any) -> None:
    """Close a transport that can be closed (test doubles); a System on the
    shared server only drops its gRPC channel, never the server."""
    close = getattr(system, "close", None)
    if callable(close):
        result = close()
        if inspect.isawaitable(result):
            await result


class PersistentPx4CommandAdapter:
    """Maintains a MAVSDK connection and exposes PX4 command operations.

    The adapter never imports MAVSDK at module import time. Tests can inject a
    factory that returns a fake MAVSDK-like object with core, telemetry, and
    action attributes.
    """

    def __init__(
        self,
        *,
        endpoint: str | None = None,
        mavlink_endpoint: str | None = None,
        enabled: bool = True,
        system_factory: MavsdkSystemFactory | None = None,
        reconnect_backoff_seconds: float = 1.0,
        stale_after_seconds: float = 3.0,
        connection_timeout_seconds: float = _DEFAULT_CONNECTION_TIMEOUT_SECONDS,
        heartbeat_timeout_seconds: float = HEARTBEAT_TIMEOUT_S,
        call_timeout_seconds: float = PX4_CALL_TIMEOUT_SECONDS,
    ):
        if not math.isfinite(connection_timeout_seconds) or connection_timeout_seconds <= 0.0:
            raise ValueError("connection_timeout_seconds must be a positive finite value")
        # The PX4 link's gRPC address (``iii-px4-link.service``).
        endpoint = endpoint or px4_link_endpoint()
        self.endpoint = endpoint
        self.enabled = enabled
        self.system_factory = system_factory or default_mavsdk_system_factory
        self.reconnect_backoff_seconds = reconnect_backoff_seconds
        self.stale_after_seconds = stale_after_seconds
        self.connection_timeout_seconds = connection_timeout_seconds
        self.call_timeout_seconds = call_timeout_seconds
        self._streams = StreamMonitor(CLIENT_NAME, LOGGER, heartbeat_timeout_s=heartbeat_timeout_seconds)
        self._system: Any | None = None
        self._monitor_task: asyncio.Task | None = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._stopped = asyncio.Event()
        self._lock = threading.RLock()
        self._status = Px4CommandTransportStatus(
            enabled=enabled,
            endpoint=endpoint,
            mavlink_endpoint=mavlink_endpoint or px4_link_mavlink_endpoint(),
            connected=False,
            source_availability=SourceAvailability.DEGRADED.value,
            degraded_reason=(
                "PX4 MAVSDK command transport has not connected yet"
                if enabled
                else "PX4 MAVSDK command transport is disabled by configuration"
            ),
        )

    async def start(self) -> None:
        self._loop = asyncio.get_running_loop()
        if not self.enabled:
            self._set_status(
                connected=False,
                source_availability=SourceAvailability.DEGRADED.value,
                degraded_reason="PX4 MAVSDK command transport is disabled by configuration",
            )
            return
        if self._monitor_task is None or self._monitor_task.done():
            self._stopped = asyncio.Event()
            self._monitor_task = asyncio.create_task(self._monitor(), name="iii-px4-command-adapter")

    async def stop(self) -> None:
        self._stopped.set()
        task = self._monitor_task
        self._monitor_task = None
        if task is not None:
            task.cancel()
            try:
                await task
            except (asyncio.CancelledError, asyncio.TimeoutError):  # silent: cancelled on purpose
                pass
        await self._close_system()
        self._loop = None
        self._set_status(connected=False)

    def run_blocking(self, operation: Callable[["PersistentPx4CommandAdapter"], Awaitable[Px4CommandTelemetry]]) -> Px4CommandTelemetry:
        loop = self._loop
        if loop is None or loop.is_closed():
            return _run_async_blocking(operation(self))
        try:
            running_loop = asyncio.get_running_loop()
        except RuntimeError:
            running_loop = None
        if running_loop is loop:
            raise RuntimeError("PX4 command dispatch cannot block the adapter event loop")
        return asyncio.run_coroutine_threadsafe(operation(self), loop).result()

    def status(self) -> Px4CommandTransportStatus:
        with self._lock:
            status = self._status
        if (
            status.enabled
            and status.connected
            and status.last_update_at is not None
            and (datetime.now(timezone.utc) - status.last_update_at).total_seconds() > self.stale_after_seconds
        ):
            status = self._status_with(
                status,
                connected=False,
                source_availability=SourceAvailability.DEGRADED.value,
                degraded_reason="PX4 MAVSDK telemetry is stale",
            )
        return status

    async def arm(self) -> Px4CommandTelemetry:
        await self._bounded(self._require_connected().action.arm(), "arm")
        return self.cached_telemetry()

    async def takeoff(self) -> Px4CommandTelemetry:
        await self._bounded(self._require_connected().action.takeoff(), "takeoff")
        return self.cached_telemetry()

    async def land(self) -> Px4CommandTelemetry:
        await self._bounded(self._require_connected().action.land(), "land")
        return self.cached_telemetry()

    async def hold(self) -> Px4CommandTelemetry:
        await self._bounded(self._require_connected().action.hold(), "hold")
        return self.cached_telemetry()

    async def _bounded(self, call: Awaitable[Any], what: str) -> Any:
        """``call``'s result, or TimeoutError after ``call_timeout_seconds``.

        mavsdk_server hands a command's result to the client through its user
        callback queue; a result dropped there (queue overflow) would hold the
        call forever. PX4 may still have acted on the command.
        """
        try:
            return await asyncio.wait_for(call, timeout=self.call_timeout_seconds)
        except asyncio.TimeoutError as exc:
            raise TimeoutError(
                f"PX4 {what}: no result from the PX4 link within {self.call_timeout_seconds:.1f} s; "
                "PX4 may have acted on it, check the vehicle state"
            ) from exc

    async def read_parameters(self, names: Iterable[str]) -> dict[str, int | float | None]:
        """PX4 parameter values by name; None for one that cannot be read.

        A parameter is int32 or float32 and MAVSDK reads each through its own
        call, so the integer read is tried first and the float read second.
        """
        param = self._require_connected().param
        values: dict[str, int | float | None] = {}
        for name in names:
            value: int | float | None = None
            for read in (param.get_param_int, param.get_param_float):
                try:
                    value = await self._bounded(read(name), f"parameter read {name}")
                    break
                except Exception:
                    continue
            values[name] = value
        return values

    async def read_all_parameters(self) -> dict[str, int | float]:
        """Every parameter PX4 lists, typed as PX4 stores it; nothing is written."""
        param = self._require_connected().param
        every = await asyncio.wait_for(param.get_all_params(), timeout=_ALL_PARAMETERS_TIMEOUT_SECONDS)
        values: dict[str, int | float] = {item.name: int(item.value) for item in every.int_params}
        values.update({item.name: float(item.value) for item in every.float_params})
        return values

    async def stored_mission_items(self) -> int:
        """The number of mission items PX4 holds (a plan uploaded from a ground station)."""
        system = self._require_connected()
        items = await asyncio.wait_for(system.mission_raw.download_mission(), timeout=15.0)
        return len(items)

    async def write_parameter(self, name: str, value: int | float) -> None:
        """Set one PX4 parameter with the type of the given value."""
        param = self._require_connected().param
        if isinstance(value, float):
            await self._bounded(param.set_param_float(name, value), f"parameter write {name}")
        else:
            await self._bounded(param.set_param_int(name, int(value)), f"parameter write {name}")

    async def reboot_flight_controller(self) -> None:
        await self._bounded(self._require_connected().action.reboot(), "reboot")

    def cached_telemetry(self) -> Px4CommandTelemetry:
        """Return the persistent monitor's latest telemetry without blocking.

        MAVSDK telemetry subscriptions can take multiple seconds to produce their
        first sample. Command acknowledgement must not open fresh subscriptions:
        doing so can consume PX4's preflight auto-disarm window between Arm and
        Takeoff. Authoritative post-command state continues to arrive through the
        persistent monitor and the vehicle-state endpoint.
        """
        status = self.status()
        return Px4CommandTelemetry(
            armed=status.armed,
            flight_mode=status.flight_mode,
            nav_state=status.nav_state,
            in_air=status.in_air,
            arming_checks_passed=status.arming_checks_passed,
        )

    async def telemetry_snapshot(self) -> Px4CommandTelemetry:
        system = self._require_connected()
        armed = await self._first_or_none(system.telemetry.armed())
        flight_mode = await self._first_or_none(system.telemetry.flight_mode())
        in_air = await self._first_or_none(system.telemetry.in_air())
        snapshot = Px4CommandTelemetry(
            armed=None if armed is None else bool(armed),
            flight_mode=None if flight_mode is None else str(flight_mode),
            nav_state=None if flight_mode is None else self._normalise_nav_state(str(flight_mode)),
            in_air=None if in_air is None else bool(in_air),
        )
        self._set_telemetry(snapshot)
        return snapshot

    async def _monitor(self) -> None:
        while not self._stopped.is_set():
            try:
                self._set_status(
                    connected=False,
                    source_availability=SourceAvailability.UNAVAILABLE.value,
                    degraded_reason=f"connecting to the PX4 link at {self.endpoint}",
                    last_error=None,
                    increment_reconnect=True,
                )
                loop = asyncio.get_running_loop()
                attempt_deadline = loop.time() + self.connection_timeout_seconds
                self._system = await self._create_system(attempt_deadline)
                self._set_status(
                    degraded_reason=f"waiting for PX4's heartbeat on the PX4 link at {self.endpoint}",
                )
                # One System until its streams end (the server went away): a
                # PX4 that is away or quiet keeps it (module docstring).
                await self._stream_telemetry_until_link_fails(self._system)
                await self._close_system()
                self._set_status(last_error="the PX4 link's telemetry streams ended")
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self._set_status(
                    connected=False,
                    source_availability=SourceAvailability.DEGRADED.value,
                    degraded_reason="PX4 MAVSDK command transport unavailable",
                    last_error=str(exc),
                )
                try:
                    await self._close_system()
                except Exception as cleanup_exc:
                    self._set_status(last_error=f"{exc}; PX4 cleanup failed: {cleanup_exc}")
            try:
                await asyncio.wait_for(self._stopped.wait(), timeout=self.reconnect_backoff_seconds)
            except TimeoutError:  # silent: the backoff elapsed; the next attempt follows
                pass

    async def _create_system(self, deadline: float) -> Any:
        created = self.system_factory(self.endpoint)
        if inspect.isawaitable(created):
            remaining = deadline - asyncio.get_running_loop().time()
            if remaining <= 0.0:
                raise TimeoutError("PX4 MAVSDK connection attempt timed out during factory")
            try:
                return await asyncio.wait_for(created, timeout=remaining)
            except TimeoutError as exc:
                raise TimeoutError("PX4 MAVSDK connection attempt timed out during factory") from exc
        if asyncio.get_running_loop().time() >= deadline:
            await _close_mavsdk_system(created)
            raise TimeoutError("PX4 MAVSDK connection attempt timed out during factory")
        return created

    async def _stream_telemetry_until_link_fails(self, system: Any) -> None:
        """Follow the System until one of its streams ends or fails (the PX4
        link's gRPC server went away). A lost PX4 keeps the System: the
        heartbeat stream resumes when PX4 is back."""
        names = [HEARTBEAT_STREAM, "flight_mode", "in_air"]
        tasks = [
            asyncio.create_task(self._watch_telemetry(system.telemetry.armed(), HEARTBEAT_STREAM)),
            asyncio.create_task(self._watch_telemetry(system.telemetry.flight_mode(), "flight_mode")),
            asyncio.create_task(self._watch_telemetry(system.telemetry.in_air(), "in_air")),
        ]
        health = getattr(system.telemetry, "health", None)
        if callable(health):
            names.append("health")
            tasks.append(
                asyncio.create_task(
                    self._watch_telemetry(health(), "arming_checks_passed")
                )
            )
        LOGGER.info(
            "PX4 link client %s: following %s on %s (PX4 heartbeat timeout %.1f s; no "
            "connection-state subscription)",
            CLIENT_NAME, ", ".join(names), self.endpoint, self._streams.heartbeat_timeout_s,
        )
        # Neither guard ends the follow.
        guards = [
            asyncio.create_task(self._heartbeat_watchdog()),
            asyncio.create_task(self._streams.probe_loop()),
        ]
        try:
            done, _pending = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                if task.cancelled():
                    continue
                exc = task.exception()
                if exc is not None:
                    raise exc
        finally:
            for task in tasks + guards:
                if not task.done():
                    task.cancel()
            await asyncio.gather(*tasks, *guards, return_exceptions=True)

    async def _heartbeat_watchdog(self) -> None:
        period = min(0.5, self._streams.heartbeat_timeout_s / 4.0)
        while True:
            await asyncio.sleep(period)
            with self._lock:
                # The held state, not status(): that one already reads a stale
                # transport as disconnected and would hide the loss.
                connected = self._status.connected
            if connected and not self._streams.heartbeat_fresh():
                # PX4 went quiet; mavsdk_server keeps the System and the
                # streams, and the next heartbeat makes the transport available.
                self._streams.heartbeat_lost("PX4 commands are refused until it returns")
                self._set_status(
                    connected=False,
                    source_availability=SourceAvailability.DEGRADED.value,
                    degraded_reason="PX4 MAVSDK connection lost",
                )

    def streams(self) -> dict[str, Any]:
        """The followed streams' timing (``StreamMonitor.snapshot``)."""
        snapshot = self._streams.snapshot()
        age = self._streams.heartbeat_age()
        snapshot["heartbeat_age_s"] = None if age is None else round(age, 2)
        return snapshot

    async def _watch_telemetry(self, stream: Any, field_name: str) -> None:
        async for value in stream:
            self._streams.sample(_STREAM_NAMES.get(field_name, field_name))
            back = False
            with self._lock:
                current = self._status
                fields = {
                    "armed": current.armed,
                    "flight_mode": current.flight_mode,
                    "nav_state": current.nav_state,
                    "in_air": current.in_air,
                    "arming_checks_passed": current.arming_checks_passed,
                }
                if field_name == "armed":
                    fields["armed"] = bool(value)
                elif field_name == "flight_mode":
                    fields["flight_mode"] = str(value)
                    fields["nav_state"] = self._normalise_nav_state(str(value))
                elif field_name == "in_air":
                    fields["in_air"] = bool(value)
                elif field_name == "arming_checks_passed":
                    fields["arming_checks_passed"] = bool(
                        getattr(value, "is_armable", False)
                    )
                now = _utc_now()
                if field_name == "armed":
                    # Once per PX4 heartbeat: the connection.
                    back = not current.connected
                    self._status = self._status_with(
                        current,
                        connected=True,
                        source_availability=SourceAvailability.AVAILABLE.value,
                        degraded_reason=None,
                        last_heartbeat_at=now,
                        last_update_at=now,
                        **fields,
                    )
                else:
                    self._status = self._status_with(current, last_update_at=now, **fields)
            if back:
                self._streams.heartbeat_back()

    async def _close_system(self) -> None:
        system = self._system
        self._system = None
        current_status = self.status()
        self._set_status(
            connected=False,
            source_availability=SourceAvailability.DEGRADED.value,
            degraded_reason=(
                current_status.degraded_reason
                or "PX4 MAVSDK command transport is disconnected"
            ),
        )
        if system is None:
            return
        await _close_mavsdk_system(system)

    def _require_connected(self) -> Any:
        status = self.status()
        if not status.enabled:
            raise RuntimeError(status.degraded_reason or "PX4 command transport is disabled")
        if not status.command_available or self._system is None:
            raise RuntimeError(status.degraded_reason or "PX4 command transport is not connected")
        return self._system

    async def _first_or_none(self, stream: Any) -> Any:
        try:
            async for value in stream:
                return value
            return None
        finally:
            await _close_stream(stream)

    def _set_telemetry(self, telemetry: Px4CommandTelemetry) -> None:
        self._set_status(
            connected=True,
            source_availability=SourceAvailability.AVAILABLE.value,
            degraded_reason=None,
            armed=telemetry.armed,
            flight_mode=telemetry.flight_mode,
            nav_state=telemetry.nav_state,
            in_air=telemetry.in_air,
            arming_checks_passed=telemetry.arming_checks_passed,
            last_update_at=_utc_now(),
        )

    def _set_status(self, *, increment_reconnect: bool = False, **changes: Any) -> None:
        with self._lock:
            current = self._status
            reconnect_attempts = current.reconnect_attempts + 1 if increment_reconnect else current.reconnect_attempts
            if "reconnect_attempts" not in changes:
                changes["reconnect_attempts"] = reconnect_attempts
            self._status = self._status_with(current, **changes)

    def _status_with(self, status: Px4CommandTransportStatus, **changes: Any) -> Px4CommandTransportStatus:
        values = status.as_dict()
        values.update(changes)
        values["last_heartbeat_at"] = self._parse_dt(values["last_heartbeat_at"])
        values["last_update_at"] = self._parse_dt(values["last_update_at"])
        return Px4CommandTransportStatus(
            enabled=bool(values["enabled"]),
            endpoint=str(values["endpoint"]),
            mavlink_endpoint=values.get("mavlink_endpoint"),
            connected=bool(values["connected"]),
            source_availability=str(values["source_availability"]),
            degraded_reason=values["degraded_reason"],
            last_heartbeat_at=values["last_heartbeat_at"],
            last_update_at=values["last_update_at"],
            armed=values["armed"],
            flight_mode=values["flight_mode"],
            nav_state=values["nav_state"],
            in_air=values["in_air"],
            arming_checks_passed=values["arming_checks_passed"],
            reconnect_attempts=int(values["reconnect_attempts"]),
            last_error=values["last_error"],
        )

    def _parse_dt(self, value: Any) -> datetime | None:
        if value is None or isinstance(value, datetime):
            return value
        if isinstance(value, str):
            return datetime.fromisoformat(value)
        raise TypeError(f"unsupported datetime value: {value!r}")

    def _normalise_nav_state(self, flight_mode: str) -> str:
        key = flight_mode.strip().lower()
        if "hold" in key or "loiter" in key:
            return "hold"
        if "takeoff" in key:
            return "takeoff"
        if "land" in key:
            return "land"
        if "mission" in key:
            return "mission"
        if "offboard" in key:
            return "offboard"
        if "position" in key or "posctl" in key:
            return "position"
        if "manual" in key:
            return "manual"
        if "fail" in key:
            return "failsafe"
        return key or "unknown"


class Px4CommandHandlers:
    def __init__(
        self,
        *,
        adapter: PersistentPx4CommandAdapter,
        event_log: RuntimeEventLog,
        vehicle_state_provider: Any | None = None,
        command_gate: Any | None = None,
        transition_tracker: Any | None = None,
        hold_reconciler: Any | None = None,
        landing_timeout_seconds: float = 60.0,
    ):
        self.adapter = adapter
        self.event_log = event_log
        self.vehicle_state_provider = vehicle_state_provider
        self.command_gate = command_gate
        self.transition_tracker = transition_tracker
        self.hold_reconciler = hold_reconciler
        self.landing_timeout_seconds = landing_timeout_seconds

    def register(self, registry: DispatchRegistry) -> None:
        for command_id in PX4_COMMANDS:
            registry.register_action(
                command_id,
                self.handle,
                permission=HandlerPermission.FLIGHT_CRITICAL,
                transport="mavsdk",
                summary=f"PX4 command {command_id}",
            )

    def handle(self, request: CommandRequest) -> ActionStartResponse:
        self.event_log.record_command_request(
            command_id=request.command_id,
            request_id=request.request_id,
            source=EventSource.RUNTIME,
            client_label=request.client_label,
            mutating=True,
        )
        command = PX4_COMMANDS.get(request.command_id)
        if command is None:
            return self._reject(request, "unsupported PX4 command", ErrorCode.HANDLER_UNAVAILABLE)

        status = self.adapter.status()
        if not status.command_available:
            return self._reject(
                request,
                status.degraded_reason or "PX4 command transport is not available",
                ErrorCode.DEGRADED_STATE,
                details=status.as_dict(),
            )
        if self.command_gate is not None:
            rejection_reason = self.command_gate.rejection_reason(request.command_id)
            if rejection_reason is not None:
                return self._reject(
                    request,
                    rejection_reason,
                    ErrorCode.DEGRADED_STATE,
                    details={"control": self.command_gate.control_state().model_dump(mode="json")},
                )
        elif request.command_id in DANGEROUS_PX4_COMMANDS and self.vehicle_state_provider is not None:
            rejection_reason = self.vehicle_state_provider.dangerous_command_rejection_reason()
            if rejection_reason is not None:
                return self._reject(
                    request,
                    rejection_reason,
                    ErrorCode.DEGRADED_STATE,
                    details={"vehicle": self.vehicle_state_provider.state().model_dump(mode="json")},
                )

        try:
            telemetry = self.adapter.run_blocking(command)
        except Exception as exc:
            return self._reject(request, str(exc), ErrorCode.INTERNAL_ERROR)

        self.event_log.record_command_decision(
            command_id=request.command_id,
            request_id=request.request_id,
            accepted=True,
            reason=None,
            source=EventSource.RUNTIME,
            client_label=request.client_label,
            mutating=True,
        )
        transition = None
        if self.transition_tracker is not None and request.command_id in PX4_TRANSITION_TARGETS:
            transition = self.transition_tracker.start(
                command_id=request.command_id,
                request_id=request.request_id,
                target=PX4_TRANSITION_TARGETS[request.command_id],
                timeout_seconds=(
                    self.landing_timeout_seconds
                    if request.command_id == CommandId.PX4_LAND.value
                    else PX4_TRANSITION_TIMEOUT_SECONDS.get(request.command_id)
                ),
            )
        if self.hold_reconciler is not None and request.command_id == CommandId.PX4_HOLD.value:
            self.hold_reconciler.record_hold(
                request_id=request.request_id,
                command_id=request.command_id,
            )
        return ActionStartResponse(
            request_id=request.request_id,
            command_id=request.command_id,
            accepted=True,
            started=transition is not None,
            result={
                "transport": self.adapter.status().as_dict(),
                "telemetry": {
                    "armed": telemetry.armed,
                    "flight_mode": telemetry.flight_mode,
                    "nav_state": telemetry.nav_state,
                    "in_air": telemetry.in_air,
                },
                "transition": transition.as_dict() if transition else None,
            },
        )

    def _reject(
        self,
        request: CommandRequest,
        reason: str,
        code: ErrorCode,
        *,
        details: dict[str, Any] | None = None,
    ) -> ActionStartResponse:
        self.event_log.record_command_decision(
            command_id=request.command_id,
            request_id=request.request_id,
            accepted=False,
            reason=reason,
            source=EventSource.RUNTIME,
            client_label=request.client_label,
            mutating=True,
        )
        return ActionStartResponse(
            request_id=request.request_id,
            command_id=request.command_id,
            accepted=False,
            started=False,
            message=reason,
            rejection=CommandRejection(
                code=code,
                message=reason,
                request_id=request.request_id,
                command_id=request.command_id,
                details=details or {},
                retryable=True,
                degraded_reason=reason if code == ErrorCode.DEGRADED_STATE else None,
            ),
            result={"transport": self.adapter.status().as_dict()},
        )


def _run_async_blocking(awaitable: Awaitable[Px4CommandTelemetry]) -> Px4CommandTelemetry:
    try:
        asyncio.get_running_loop()
    except RuntimeError:  # silent: a status read never fails; the fallback stands in
        return asyncio.run(awaitable)
    raise RuntimeError("PX4 command dispatch cannot run inside an active event loop")


PX4_COMMANDS: dict[str, Callable[[PersistentPx4CommandAdapter], Awaitable[Px4CommandTelemetry]]] = {
    CommandId.PX4_ARM.value: lambda adapter: adapter.arm(),
    CommandId.PX4_TAKEOFF.value: lambda adapter: adapter.takeoff(),
    CommandId.PX4_LAND.value: lambda adapter: adapter.land(),
    CommandId.PX4_HOLD.value: lambda adapter: adapter.hold(),
}

DANGEROUS_PX4_COMMANDS = {
    CommandId.PX4_ARM.value,
    CommandId.PX4_TAKEOFF.value,
    CommandId.PX4_LAND.value,
}

PX4_TRANSITION_TARGETS = {
    CommandId.PX4_TAKEOFF.value: "px4_takeoff",
    CommandId.PX4_LAND.value: "px4_land",
    CommandId.PX4_HOLD.value: "px4_hold",
}

PX4_TRANSITION_TIMEOUT_SECONDS = {
    # Descent duration depends on current altitude; this confirms completion of
    # an accepted PX4 command and is separate from the transport timeout.
    CommandId.PX4_LAND.value: 60.0,
}


def register_px4_command_handlers(
    registry: DispatchRegistry,
    *,
    adapter: PersistentPx4CommandAdapter,
    event_log: RuntimeEventLog,
    vehicle_state_provider: Any | None = None,
    command_gate: Any | None = None,
    transition_tracker: Any | None = None,
    hold_reconciler: Any | None = None,
    landing_timeout_seconds: float = 60.0,
) -> Px4CommandHandlers:
    handlers = Px4CommandHandlers(
        adapter=adapter,
        event_log=event_log,
        vehicle_state_provider=vehicle_state_provider,
        command_gate=command_gate,
        transition_tracker=transition_tracker,
        hold_reconciler=hold_reconciler,
        landing_timeout_seconds=landing_timeout_seconds,
    )
    handlers.register(registry)
    return handlers

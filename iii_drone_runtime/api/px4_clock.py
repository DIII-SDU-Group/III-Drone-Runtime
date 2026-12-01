"""Keep PX4's real-time clock on UTC when PX4 has no GPS time.

PX4 sets its clock from GPS once it has a fix, and only when it is off by
5 s or more (``SET_CLOCK_DRIFT_TIME_S`` in PX4's GPS driver: setting the time
on NuttX briefly pauses interrupts). Without GPS (the OptiTrack lab, a bench)
nothing corrects it: PX4's ``time_persistor`` restores the time saved at the
last power-off, so the clock falls behind by every power-off, and MAVLink
``SYSTEM_TIME`` from a ground station or companion is ignored once that
restored time counts as valid. Log names and dates are then wrong.

The keeper sets PX4's clock from the onboard computer through the PX4 shell
(``date -u -s``), and only when all of these hold:

- PX4 reports no GPS fix: with a fix, GPS owns the clock;
- the onboard computer's clock is synchronized (chrony settled), so it is a
  trustworthy UTC source;
- the aircraft is disarmed;
- PX4 is off by at least PX4's own GPS threshold (5 s), so the two sources
  never trade small corrections.

Both sources are UTC. A GPS fix that arrives just as the keeper sets the clock
agrees with it within a second, below GPS's threshold, so neither undoes the
other. PX4 has no time zone: its clock, log names (``SDLOG_UTC_OFFSET`` 0)
and ULog timestamps are UTC, like the onboard computer's clock and the
rosbags; local time is only for display.

The keeper reads PX4's time with ``date -u`` in the same shell (PX4 does not
stream ``SYSTEM_TIME`` on a link in Normal mode, as the Pi's link is) and the
GPS fix from ``GPS_RAW_INT``, on the Runtime API's own MAVSDK connection. It
never touches PX4's monotonic timestamps or the uXRCE-DDS time
synchronization.
"""

from __future__ import annotations

import asyncio
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import re
import time
from typing import Any, Callable

from .clock_sync import ClockSyncState

# PX4's GPS driver threshold (SET_CLOCK_DRIFT_TIME_S).
DRIFT_THRESHOLD_SECONDS = 5.0
CHECK_INTERVAL_SECONDS = 30.0
# The first check after connecting, so a clock restored at boot is fixed soon.
FIRST_CHECK_SECONDS = 5.0
# A PX4 time reading older than this is not used.
SAMPLE_MAX_AGE_SECONDS = 2 * CHECK_INTERVAL_SECONDS
SHELL_REPLY_TIMEOUT_SECONDS = 3.0
# After setting the clock, wait this long before setting it again, so a
# setting PX4 ignored cannot repeat every check.
RETRY_AFTER_SET_SECONDS = 60.0
# GPS_RAW_INT fix types that carry UTC time.
GPS_TIME_FIX_TYPES = {"FIX_2D", "FIX_3D", "FIX_DGPS", "RTK_FLOAT", "RTK_FIXED"}

_MONTHS = ("Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec")
# NuttX date output, e.g. "Tue, Dec 01 10:59:30 2026".
_DATE_LINE = re.compile(
    r"\b(Jan|Feb|Mar|Apr|May|Jun|Jul|Aug|Sep|Oct|Nov|Dec) +(\d{1,2}) +"
    r"(\d{2}):(\d{2}):(\d{2}) +(\d{4})\b"
)


def parse_date_output(text: str) -> datetime | None:
    """The last UTC time printed by NuttX ``date -u`` in ``text``."""
    matches = list(_DATE_LINE.finditer(text))
    if not matches:
        return None
    month, day, hour, minute, second, year = matches[-1].groups()
    try:
        return datetime(int(year), _MONTHS.index(month) + 1, int(day), int(hour),
                        int(minute), int(second), tzinfo=timezone.utc)
    except ValueError:
        return None


@dataclass(frozen=True)
class ClockDecision:
    set_clock: bool
    reason: str
    offset_seconds: float | None = None


def decide(
    *,
    offset_seconds: float | None,
    gps_fix: str | None,
    host_clock: ClockSyncState,
    armed: bool | None,
    threshold_seconds: float = DRIFT_THRESHOLD_SECONDS,
) -> ClockDecision:
    """Whether to set PX4's clock now; ``offset_seconds`` is PX4 minus UTC."""
    if offset_seconds is None:
        return ClockDecision(False, "PX4's time has not been received")
    if gps_fix in GPS_TIME_FIX_TYPES:
        return ClockDecision(False, f"PX4 follows GPS time ({gps_fix})", offset_seconds)
    if not host_clock.applicable or not host_clock.settled:
        return ClockDecision(
            False, f"the onboard clock is not a UTC source yet: {host_clock.detail}", offset_seconds
        )
    if armed is not False:
        return ClockDecision(False, "the clock is only set while disarmed", offset_seconds)
    if abs(offset_seconds) < threshold_seconds:
        return ClockDecision(False, "PX4's clock is within the threshold", offset_seconds)
    return ClockDecision(True, "PX4's clock is off and has no GPS time", offset_seconds)


def date_command(utc: datetime) -> str:
    """A NuttX ``date`` command that sets ``utc`` (format MMM DD HH:MM:SS YYYY)."""
    utc = utc.astimezone(timezone.utc)
    return (
        f'date -u -s "{_MONTHS[utc.month - 1]} {utc.day:02d} '
        f'{utc:%H:%M:%S} {utc.year}"'
    )


def describe_offset(offset_seconds: float) -> str:
    magnitude = abs(offset_seconds)
    direction = "behind" if offset_seconds < 0 else "ahead"
    if magnitude < 60:
        return f"{magnitude:.1f} s {direction}"
    minutes = int(magnitude // 60)
    if minutes < 60:
        return f"{minutes} min {direction}"
    return f"{minutes // 60} h {minutes % 60} min {direction}"


@dataclass(frozen=True)
class Px4ClockState:
    enabled: bool
    offset_seconds: float | None
    source: str
    detail: str
    gps_fix: str | None = None
    last_set_at: str | None = None
    last_set_offset_seconds: float | None = None
    last_error: str | None = None

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


class Px4ClockKeeper:
    """Runs beside the PX4 adapter's telemetry on its MAVSDK connection."""

    def __init__(
        self,
        *,
        enabled: bool,
        host_clock: Callable[[], ClockSyncState],
        event: Callable[[str], None] | None = None,
        check_interval_seconds: float = CHECK_INTERVAL_SECONDS,
        wall_clock: Callable[[], float] = time.time,
        monotonic: Callable[[], float] = time.monotonic,
    ):
        self.enabled = enabled
        self._host_clock = host_clock
        self._event = event
        self._interval = check_interval_seconds
        self._wall = wall_clock
        self._monotonic = monotonic
        self._sample: tuple[float, float] | None = None  # (offset, received monotonic)
        self._gps_fix: str | None = None
        self._last_set: tuple[float, str, float] | None = None  # (monotonic, iso, offset)
        self._last_error: str | None = None
        self._shell_text = ""
        self._decision = ClockDecision(False, "PX4's time has not been received")

    # -- inputs --------------------------------------------------------------

    def record_offset(self, offset_seconds: float) -> None:
        self._sample = (offset_seconds, self._monotonic())

    def record_gps_fix(self, fix_type: Any) -> None:
        name = getattr(fix_type, "name", None) or str(fix_type)
        self._gps_fix = name.rsplit(".", 1)[-1]

    def offset_seconds(self) -> float | None:
        if self._sample is None:
            return None
        offset, received = self._sample
        if self._monotonic() - received > SAMPLE_MAX_AGE_SECONDS:
            return None
        return offset

    # -- state ---------------------------------------------------------------

    def state(self) -> Px4ClockState:
        if not self.enabled:
            return Px4ClockState(False, None, "not managed", "this profile's PX4 keeps its own clock")
        offset = self.offset_seconds()
        if self._gps_fix in GPS_TIME_FIX_TYPES:
            source = "gps"
        elif offset is not None and abs(offset) < DRIFT_THRESHOLD_SECONDS:
            source = "onboard computer" if self._last_set else "in sync"
        else:
            source = "unsynchronized"
        detail = self._decision.reason
        if offset is not None:
            detail = f"PX4 is {describe_offset(offset)} of UTC; {detail}"
        last = self._last_set
        return Px4ClockState(
            True, offset, source, detail, self._gps_fix,
            last[1] if last else None, last[2] if last else None, self._last_error,
        )

    # -- the loop ------------------------------------------------------------

    def evaluate(self, armed: bool | None) -> ClockDecision:
        decision = decide(
            offset_seconds=self.offset_seconds(),
            gps_fix=self._gps_fix,
            host_clock=self._host_clock(),
            armed=armed,
        )
        if (
            decision.set_clock
            and self._last_set is not None
            and self._monotonic() - self._last_set[0] < RETRY_AFTER_SET_SECONDS
        ):
            decision = ClockDecision(
                False, "set recently; waiting for PX4 to report the new time", decision.offset_seconds
            )
        self._decision = decision
        return decision

    async def set_clock(self, system: Any, offset_seconds: float) -> None:
        # date takes whole seconds: send it on the next second boundary.
        now = self._wall()
        target = int(now) + 1
        await asyncio.sleep(max(0.0, target - now))
        command = date_command(datetime.fromtimestamp(target, timezone.utc))
        await system.shell.send(command)
        stamp = datetime.fromtimestamp(target, timezone.utc).isoformat()
        self._last_set = (self._monotonic(), stamp, offset_seconds)
        self._last_error = None
        if self._event is not None:
            self._event(
                f"PX4 clock set from the onboard computer to {stamp} "
                f"(it was {describe_offset(offset_seconds)} of UTC; no GPS time)"
            )

    async def run(
        self,
        system: Any,
        armed: Callable[[], bool | None],
        exclusive: asyncio.Lock | None = None,
    ) -> None:
        """Watch PX4's time and GPS fix and correct the clock; never returns.

        Each check holds ``exclusive``, which the PX4 log stager holds while
        it lists and downloads logs, so their MAVLink traffic never
        interleaves.
        """
        if not self.enabled:
            await asyncio.Event().wait()
        exclusive = exclusive or asyncio.Lock()
        self._shell_text = ""
        watchers = [asyncio.create_task(self._watch_shell(system))]
        gps_info = getattr(system.telemetry, "gps_info", None)
        if callable(gps_info):
            watchers.append(asyncio.create_task(self._watch_gps(gps_info())))
        delay = FIRST_CHECK_SECONDS if self._interval >= FIRST_CHECK_SECONDS else self._interval
        try:
            while True:
                await asyncio.sleep(delay)
                delay = self._interval
                try:
                    async with exclusive:
                        await self.read_px4_offset(system)
                        decision = self.evaluate(armed())
                        if decision.set_clock and decision.offset_seconds is not None:
                            await self.set_clock(system, decision.offset_seconds)
                            # Let the shell finish echoing the set command (it
                            # contains a date) before reading the clock back.
                            await asyncio.sleep(1.0)
                            await self.read_px4_offset(system)
                except asyncio.CancelledError:
                    raise
                except Exception as exc:  # the clock is secondary to the link
                    self._last_error = f"PX4 clock check failed: {exc}"
        finally:
            for watcher in watchers:
                watcher.cancel()
            await asyncio.gather(*watchers, return_exceptions=True)

    async def read_px4_offset(self, system: Any) -> float | None:
        """Ask PX4's shell for its UTC time; record PX4 minus this computer's."""
        self._shell_text = ""
        sent = self._wall()
        await system.shell.send("date -u")
        deadline = self._monotonic() + SHELL_REPLY_TIMEOUT_SECONDS
        while self._monotonic() < deadline:
            px4_time = parse_date_output(self._shell_text)
            if px4_time is not None:
                # date prints whole seconds; compare with the middle of the round trip.
                midpoint = (sent + self._wall()) / 2
                offset = px4_time.timestamp() + 0.5 - midpoint
                self.record_offset(offset)
                return offset
            await asyncio.sleep(0.05)
        self._last_error = "PX4's shell did not answer date -u"
        return None

    async def _watch_shell(self, system: Any) -> None:
        try:
            async for chunk in system.shell.receive():
                self._shell_text = (self._shell_text + str(chunk))[-2000:]
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self._last_error = f"PX4 shell output failed: {exc}"

    async def _watch_gps(self, stream: Any) -> None:
        try:
            async for info in stream:
                self.record_gps_fix(getattr(info, "fix_type", None))
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self._last_error = f"PX4 GPS telemetry failed: {exc}"

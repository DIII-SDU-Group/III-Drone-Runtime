"""Async scheduling helpers for the runtime API process."""

from __future__ import annotations

import asyncio
import logging
from collections.abc import Callable


LOGGER = logging.getLogger("iii_drone_runtime.refresh")


async def run_blocking_refresh_periodically(
    refresh: Callable[[], None],
    *,
    interval_seconds: float,
) -> None:
    """Run a blocking state refresh without stalling the API event loop.

    A tick that raises is logged and the next tick runs. An exception used to
    end this task, and with it every live state patch it publishes, for the
    rest of the API's life: the GUI then showed the last state until a page
    reload fetched a new snapshot (2026-12-04). A repeated failure is logged
    once, and its recovery once.
    """

    name = getattr(refresh, "__name__", "state refresh")
    failing: str | None = None
    while True:
        await asyncio.sleep(interval_seconds)
        try:
            await asyncio.to_thread(refresh)
        except Exception as exc:  # the next tick tries again
            failure = f"{type(exc).__name__}: {exc}"
            if failure != failing:
                LOGGER.warning("Periodic %s failed: %s", name, failure, exc_info=exc)
            failing = failure
            continue
        if failing is not None:
            LOGGER.info("Periodic %s recovered", name)
            failing = None

import asyncio
import logging
import time

from iii_drone_runtime.async_runtime import run_blocking_refresh_periodically


def test_blocking_periodic_refresh_does_not_stall_event_loop():
    async def exercise():
        refresh_started = asyncio.Event()
        loop = asyncio.get_running_loop()

        def blocking_refresh():
            loop.call_soon_threadsafe(refresh_started.set)
            time.sleep(0.1)

        task = asyncio.create_task(
            run_blocking_refresh_periodically(blocking_refresh, interval_seconds=0.001)
        )
        try:
            await asyncio.wait_for(refresh_started.wait(), timeout=0.2)
            started = time.monotonic()
            await asyncio.sleep(0.01)
            assert time.monotonic() - started < 0.05
        finally:
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass

    asyncio.run(exercise())


class _Records(logging.Handler):
    def __init__(self):
        super().__init__(logging.INFO)
        self.messages = []

    def emit(self, record):
        self.messages.append(record.getMessage())


def test_a_failing_refresh_tick_does_not_end_the_periodic_refresh():
    # An exception used to end the task and with it every live state patch.
    async def exercise():
        calls = []
        recovered_and_ticking = asyncio.Event()
        loop = asyncio.get_running_loop()

        def flaky_refresh():
            calls.append(len(calls))
            if len(calls) <= 2:
                raise RuntimeError("ROS graph query failed")
            if len(calls) >= 4:
                loop.call_soon_threadsafe(recovered_and_ticking.set)

        task = asyncio.create_task(
            run_blocking_refresh_periodically(flaky_refresh, interval_seconds=0.001)
        )
        try:
            await asyncio.wait_for(recovered_and_ticking.wait(), timeout=1.0)
        finally:
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass

    # ROS's launch logger class does not propagate, so no caplog here.
    logger = logging.getLogger("iii_drone_runtime.refresh")
    records = _Records()
    logger.addHandler(records)
    try:
        asyncio.run(exercise())
    finally:
        logger.removeHandler(records)

    # The repeated failure is logged once, its recovery once.
    failures = [message for message in records.messages if "failed" in message]
    recoveries = [message for message in records.messages if "recovered" in message]
    assert len(failures) == 1 and "ROS graph query failed" in failures[0]
    assert len(recoveries) == 1

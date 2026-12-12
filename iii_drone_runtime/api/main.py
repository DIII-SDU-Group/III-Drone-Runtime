"""Console entrypoint for iii-runtime-api."""

from __future__ import annotations

import functools
import logging
from typing import Callable

import uvicorn

from .app import RuntimeApiSettings, create_app
from .log_setup import configure_logging, install_request_logging

LOGGER = logging.getLogger("iii_drone_runtime.main")


def _setup_drift() -> Callable[[], dict] | None:
    """This process's setup drift for ``/health`` (docs: "Setup drift"), or None without Supervision.

    Taken once every module is loaded, so their code is in the fingerprint.
    """
    try:
        from iii_drone_supervision import setup_drift
    except ImportError:
        LOGGER.warning("iii_drone_supervision is not importable; setup drift is not reported")
        return None
    return functools.partial(setup_drift.snapshot_of, setup_drift.at_process_start())


def main() -> int:
    configure_logging(logging.INFO)
    settings = RuntimeApiSettings.from_env()
    app = create_app(settings=settings)
    install_request_logging(app)
    app.state.setup_drift = _setup_drift()
    # uvicorn's loggers propagate to the configured root handler
    # (log_config=None); its per-request access log is replaced by
    # install_request_logging, which leaves out GETs and the heartbeat.
    uvicorn.run(
        app,
        host=settings.host,
        port=settings.port,
        access_log=False,
        log_config=None,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

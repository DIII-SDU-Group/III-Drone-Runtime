"""Console entrypoint for iii-runtime-api."""

from __future__ import annotations

import functools
import logging

import uvicorn

from .app import RuntimeApiSettings, create_app
from .log_setup import configure_logging, install_request_logging

LOGGER = logging.getLogger("iii_drone_runtime.main")


def _setup_drift_module():
    try:
        from iii_drone_supervision import setup_drift
    except ImportError:
        LOGGER.warning("iii_drone_supervision is not importable; setup drift is not reported")
        return None
    return setup_drift


def main() -> int:
    configure_logging(logging.INFO)
    # First thing: the env and setup files this process was started from
    # (docs: "Setup drift"); the code create_app loads is added below.
    setup_drift = _setup_drift_module()
    fingerprint = setup_drift.at_process_start() if setup_drift is not None else None
    settings = RuntimeApiSettings.from_env()
    app = create_app(settings=settings)
    install_request_logging(app)
    if setup_drift is not None:
        setup_drift.code_loaded(fingerprint)
        app.state.setup_drift = functools.partial(setup_drift.snapshot_of, fingerprint)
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

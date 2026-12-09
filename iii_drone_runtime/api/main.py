"""Console entrypoint for iii-runtime-api."""

from __future__ import annotations

import logging

import uvicorn

from .app import RuntimeApiSettings, create_app
from .log_setup import configure_logging, install_request_logging


def main() -> int:
    configure_logging(logging.INFO)
    settings = RuntimeApiSettings.from_env()
    app = create_app(settings=settings)
    install_request_logging(app)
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

# Runtime API Developer Configuration

`iii-runtime-api` is an unrestricted developer API on this research platform.
It accepts normal browser and CLI requests without a password, session token,
per-machine verifier file, receiver state, signed release identity, or firewall
policy. The default onboard environment is supplied by
`deployment/ansible/roles/runtime_control_plane/templates/runtime.env.j2`.

Useful settings are limited to normal runtime behavior:

- `III_RUNTIME_API_HOST` and `III_RUNTIME_API_PORT`
- `III_RUNTIME_API_PROFILE`
- `III_RUNTIME_API_MDNS_ENABLED` and `III_RUNTIME_API_MDNS_INSTANCE`
- `III_RUNTIME_API_PX4_ENABLED`: the Runtime API's client of the PX4 link
- `III_PX4_LINK_GRPC_PORT` (default `50051`): the PX4 link's gRPC port on
  `127.0.0.1`. `mavsdk_server` runs as its own unit (`iii-px4-link.service`) on
  the profile's MAVLink endpoint; the Runtime API and the system daemon are its
  clients.
- `III_RUNTIME_API_LOG_DIR`
- `III_FLIGHT_DATA_ROOT`: where the runtime reads flights until the system
  daemon reports its own root. PX4's logs (listed at each cut, downloaded
  on `iii flight-data pull`) and the PX4 clock are the daemon's (see the workspace's `docs/flight-data.md`).

The absence of access control does not bypass vehicle safety. Flight command
handlers still use live vehicle state to reject unsafe actions such as arming
or mode changes when their physical preconditions are not met.

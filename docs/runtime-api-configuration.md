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
- `III_RUNTIME_API_PX4_MAVLINK_ENDPOINT` and `III_RUNTIME_API_PX4_ENABLED`
- `III_RUNTIME_API_LOG_DIR`
- `III_RUNTIME_AUTO_STOP_AFTER_DISARM` (`1`/`0`): stop III automatically once
  the aircraft disarmed with no mission or custom operation active (or once
  the one active at the disarm ended while disarmed). Unset, it follows the
  profile: on for `real` and `opti_track`, off for `sim` and `hil` (their soak
  tooling flies many flights in one III session).

The absence of access control does not bypass vehicle safety. Flight command
handlers still use live vehicle state to reject unsafe actions such as arming
or mode changes when their physical preconditions are not met.

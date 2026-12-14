# III-Drone-Runtime

Runtime-host control-plane package for III-Drone.

This repository owns:

- daemon transport/client utilities for the local III system daemon.
- `iii-runtime-api`, the FastAPI service that exposes runtime/operator control
  to GUI v2 and remote CLI workflows.
- runtime-host adapters for systemd, ROS/DDS, MAVLink/MAVSDK, logs, map
  aggregation, and operator command handlers.
- boot/session-aware runtime event emission for ordinary developer diagnostics.
- small ROS-free geometry helpers used by runtime API map/projection shaping.

`III-Drone-Runtime` runs on the runtime host: the devcontainer/runtime
environment in simulation, and the onboard host in real deployments. Runtime
code must stay out of `III-Drone-GC`; the ground-control computer talks to this
package only over the runtime API.

Deployment and operator-network details are documented in
`docs/runtime-api-configuration.md` and
`../III-Drone-GC/docs/gui-v2-deployment.md`.

Useful smoke/acceptance docs:

- `../III-Drone-GC/docs/gui-v2-sim-e2e-smoke.md`
- `../III-Drone-GC/docs/gui-v2-real-profile-acceptance.md`
- `../III-Drone-GC/docs/gui-v2-security-checklist.md`

The real-aircraft workflow is authoritative in the workspace
[`field-inspection-operations.md`](https://github.com/DIII-SDU-Group/III-Drone-ros2-ws/blob/main/docs/field-inspection-operations.md).
Calibrated fixture staging in the sim E2E runner is test setup only and is never
an onboard mission input.

## Dependencies

Initial package boundaries:

- depends on `III-Drone-Contracts` for API schemas.
- depends on `III-Drone-Supervision` and `III-Drone-Interfaces` for runtime-side
  daemon/ROS integration.
- may use FastAPI, uvicorn, Pydantic, MAVSDK/pymavlink, and ROS runtime
  packages on the runtime host.
- does not depend on `III-Drone-Core` for GUI/API data shaping; runtime-facing
  math helpers live in `iii_drone_runtime.geometry` unless a future task
  explicitly narrows and documents a Core utility dependency.

## Development

```bash
python3 -m pytest test
```

From the workspace root, the full GUI v2/runtime suite is:

```bash
scripts/workspace/run_iii_test_suite.sh
```

## Handler Permission Metadata

Every command registered with `DispatchRegistry` carries explicit permission
metadata from `iii_drone_contracts.HandlerPermission`:

- `read_only`: diagnostics, status, lists, downloads, and validation calls that
  may remain available in Mission mode.
- `mutating`: operator mutations that must use the subsystem permission gate.
- `flight_critical`: PX4/control-owner/custom-operation starts that can move or
  interrupt the vehicle.
- `runtime_mutation`: daemon/system lifecycle mutations.

GUI and CLI policy reads this registry metadata through `/commands/handlers`;
it does not infer mutability from arbitrary command names. Mission mode rejects
custom-operation starts, gripper commands, perception mutations, and
configuration writes with explicit reasons while keeping declared read-only
diagnostics available.

## Operator Hold Contract

`px4.hold` is the single global flight intervention. Acceptance means the PX4
Hold request was dispatched; runtime control state then distinguishes PX4 Hold
confirmation, kinematically safe stopping of the deactivated action, and
clearing of mission/custom-operation ownership. A reconciliation timeout is a
degraded state and remains visible in control state and the event log.

Hold terminates the current autonomous run. It is not pause/resume: returning
to inspection requires a fresh explicit `mission.activate` request and fresh
eligibility validation. The inspection behavior tree's intentional recharge
cycle is separate and is the only mechanism that retains interrupted inspection
progress. There are no generic mission Resume, Abort, or Mission Land commands.

## Profile Capabilities

The `opti_track` profile flies flight basics in the OptiTrack lab: there is no
cable, payload, powerline perception or overview. Its runtime accepts only an
allowlist of commands (PX4 flight commands, mission activation, catalog and
the `mission.proceed` intent, custom-operation activation/validate/cancel with
`hover`, `fly_to_position` and `follow_waypoint_path`, configuration, runtime
and the read-only flight data status and listing). Every other
command, including one added later, is rejected before its handler with
`ErrorCode.PROFILE_RESTRICTED` and `<thing> is not available in the opti_track
profile`. `/identity` and the system domain advertise the profile's
`ProfileCapabilities` so ground control can hide unavailable controls.

Indoors PX4 positions from external vision. The runtime samples the pose
relay's health (`/opti_track/pose_relay/health`: whether it is calibrated and
forwards) and PX4's estimator fusion flags at 2 Hz and reports them, with the
EKF global origin, as the vehicle's `external_vision` block.

The relay forwards only with a body-alignment calibration from its
calibration file (`iii_drone_runtime/opti_track_calibration_file.py`:
`$CONFIG_BASE_DIR/opti_track/calibration.yaml`, a flat YAML file, written
atomically with the previous valid file kept as `.bak`). The runtime is its
only writer: when a calibration session succeeds
(`opti_track.calibration.start`) it saves the result with the session's
quality and delay and has the relay reload it
(`/opti_track/pose_relay/calibration/reload`), writing only the file and rigid
body the relay itself reports. `opti_track.calibration.import` is the
one-time migration of a calibration the retired
`/opti_track/pose_relay/body_alignment_*` parameters of the `opti_track`
living set held (in the set, or in its reconciliation shadow): refused while a
calibration file exists, for a zero alignment and for another rigid body. The mission activation preflight there requires local
position, the EKF origin, external-vision fusion of position, height and yaw,
and a healthy pose relay instead of GPS, overview, powerline, pylon, start
geometry and payload evidence.

A mission mode whose installed specification sets
`allow_activate_when_disarmed` (read from the selected catalog entry; anything
unreadable counts as false) may start there from a disarmed aircraft landed
off the cable, and the mission arms it: the preflight then requires "Aircraft
ready to arm" (disarmed, landed, PX4 arming checks passed) instead of "Aircraft
armed and airborne". Other modes, and every mode of the other profiles, start
airborne as before. PX4's arming checks gate only a start from the ground:
for an armed or airborne aircraft the "PX4 arming checks" item is advisory
(an arming hold fails them in flight too, e.g. right after a mode change).

When PX4's arming checks fail, the refusal says what PX4's `FailsafeFlags`
name (`api/px4_state.py`, `px4_flag_problems`): "PX4 arming checks have not
passed: PX4 reports battery unhealthy (PX4 has no battery status newer than
5 s, ...)". Faults (battery unhealthy, a battery warning, invalid attitude or
angular velocity, the failure detector's motor, ESC, propeller and critical
failures, geofence, wind and flight-time limits) and missing estimates (local
altitude, position and velocity, global position, home position) are named
while the flags are fresh; the vehicle status carries them as
`latest.px4_check_failures` and the full flags under
`latest.ros_uxrce.telemetry.failsafe_flags`. The link and mode requirements
III runs with (no RC, no GCS link, no PX4 mission or offboard signal) are
never named. Without a named flag the reason stays "PX4 arming checks have not
passed"; PX4's own text is then in QGroundControl and, as a MAVLink
`Preflight Fail:` line, in the PX4 link journal. Each change of the faults is
logged once (logger `iii_drone_runtime.px4_health`): a new fault at WARNING
("PX4 reports battery unhealthy (... disarmed: PX4 refuses to arm while it
lasts)"), a low battery warning and a cleared fault at INFO. Missing
estimates are not logged: they are set after every boot until PX4's estimator
converges. The same logger says once when PX4's battery status
(`/fmu/out/battery_status`) stops for more than 5 s while PX4's vehicle status
runs on (WARNING, "PX4's battery status stopped: none for 6.0 s ..."), and once
when it is back (INFO): PX4 flags the battery unhealthy 5 s after its last
battery status, and a PX4 whose battery publisher has gone altogether reports
no battery and no fault. Both topics ending together (the DDS agent stops
after a flight) is not logged. Before S023 (soak-6b, 2026-12-13) a PX4 battery status that
stopped was named nowhere in III: the arm was refused for two minutes with
"PX4 arming checks have not passed" only.

Runtime lifecycle commands are refused in flight by the system daemon, for
every entry point alike (docs/supervision-and-process-management.md 7.1): on
`real` and `opti_track` the whole-stack stop and restart, every shutdown and
stopping the DDS agent or the arming authority while PX4 reports the aircraft
armed or in the air, a state PX4 has not reported unless `force`. Boot, start
and selected-node commands are never refused (in-flight recovery). This API
adds no gate of its own and passes the daemon's refusal (`refusals`,
`overridable`) through. Its arming holds (`api/arming_holds.py`, the CLI's
lease `POST /cli/arming/hold`) are listed in docs/runtime-launch-and-node-graph.md 7. `GET /clock/status` reports the onboard chrony settledness that
gates arming and mission activation.

## Gripper

The payload domain shows the gripper only from fresh board frames: older than
2.5 s it is `unknown` and the domain stale. `latest` also carries
`gripper_status_age_s`, `gripper_commanded` (`open`/`close`/`unknown`, from
the node's `gripper_commanded` topic) with `gripper_commanded_age_s`,
`gripper_state` and `gripper_state_label` (`open` "Open", `armed` "Armed
(waiting for cable)", `closed` "Closed (latched)", `opening` "Opening (board
still reports CLOSED)", `unknown` "Unknown"), `gripper_last_refusal_reason`
and `cable_hold_reason`.

`cable_hold_reason` (`api/cable_hold.py`) is read-only evidence that the
aircraft may hang on the cable, shown by the GUI: the gripper board reports
CLOSED in a frame at most 2.5 s old, Core's combined drone awareness reports
`ON_CABLE` (fresh), or a cable mission mode (`reach_cable`, `cable_charging`,
`leave_cable`) is active or runs its tree. It refuses nothing: runtime
lifecycle commands, the flight controller reboot, the PX4 parameter baseline
and the daemon restart keep their own rules while the aircraft hangs on the
cable, because the charger/gripper node adopts the board's state on start-up
and never sends OPEN by itself.

`payload.gripper.open` and `payload.gripper.close` take
`GripperCommandParameters` (`iii_drone_contracts`). Without
`operator_override` they are refused in Mission mode and during a custom
operation action, and Open is refused (`forbidden`) unless the board reports
OPEN in a fresh frame or the fused PX4 state shows the aircraft armed and in
the air; the node's own refusal (`REFUSED`) and errors come back with its
message. Close is never refused by that check. The GC frontend's Open and
Close set `operator_override`: the command goes to the node whatever the
mission, custom operation, PX4 or board state (only a profile without payload
refuses it), with the service's `operator_override` set, so the node skips its
OPEN gate, logs a WARN naming what it overrode and keeps an overridden OPEN
until a CLOSE. The decision is in the event log with what it overrode, and the
node's message is the response's `message`. `/cli/commands` refuses
`operator_override`: it is the GUI's alone. The bench open service is the
CLI's alone.

## PX4 Link

`mavsdk_server` runs as its own unit, `iii-px4-link.service`, on the profile's
MAVLink endpoint and serves gRPC on `127.0.0.1:50051`
(`III_PX4_LINK_GRPC_PORT`). It keeps running through Runtime API and system
daemon restarts. The Runtime API (`api/px4_adapter.py`) is one of its clients,
for flight commands (arm, takeoff, land, Hold), the GUI's telemetry and PX4
parameters (the baseline check and apply); it never starts a `mavsdk_server`
of its own. It follows PX4's heartbeat (`telemetry.armed()`, once per
heartbeat; 3 s without one is a lost link), never `core.connection_state()`,
which the server never releases ([flight data: The PX4
link](../../docs/flight-data.md#the-px4-link)). One MAVSDK `System` lives
until its gRPC streams end (the server went away); then a fresh one is made
on the same server. Each MAVSDK call (arm, takeoff, land, hold, reboot, a
parameter read or write) waits at most 15 s for its result. Its stream timing
warnings and link losses log under `iii_drone_runtime.px4_link`.

The flight controller reboot (`iii px4 reboot`, `api/px4_reboot.py`) is sent
by the system daemon through the same link (daemon command `px4_reboot`).
`GET /cli/px4/reboot` lists every refusal without rebooting, `POST
/cli/px4/reboot` (`{"force": false}`) reboots, and `GET
/cli/px4/reboot/status` follows the reboot. The Runtime API adds its fused
vehicle gate (`--force` overrides only a state that cannot be read, never
armed or in flight) and refuses while a baseline is being written. The daemon
refuses unless PX4 reports disarmed and landed, no mission, custom operation,
PX4 log download or lifecycle command runs, and III's flight stack is
stopped. A baseline apply reboots through the same path; when that path
refuses, the apply still writes and verifies the parameters and reports
`reboot_needed` with the reason. While a reboot runs, a baseline apply is
refused.

A reboot drops PX4's link on purpose, so the Runtime API presents it as a
planned reboot, not a fault (`api/flight_data_monitor.py`). The daemon's
`px4_reboot` status (stages `sending`, `rebooting`, `returning`,
`parameters`, then `done` or `failed`) is published in the `flight_data`
domain (`px4_reboot`, with the Runtime API's `timeout_seconds` and
`overdue`). While it runs within `PX4_REBOOT_TIMEOUT_SECONDS` (180 s, the
CLI's `--timeout` default), the link's loss and return are info events
(`px4_reboot`, `px4_link`), a PX4 log listing error is info, and the fused
vehicle state stays stale (commands and runtime mutations stay refused) with a
reason that names the reboot and its stage and `latest.px4_reboot`. A failed
reboot, one past the timeout (`overdue`, after which the link's loss is a
fault again) and a reboot that ends without the link warn.
`III_RUNTIME_API_PX4_ENABLED=0` turns the client off.

## Flight Data

Flight data is owned by the system daemon (`iii-system-daemon`, Supervision);
the workspace's `docs/flight-data.md` is the design. A flight runs from III
boot, or the previous cut, to the next cut; the daemon decides the cuts from
PX4's telemetry, records one bag per flight, keeps the III logs in the flight,
lists PX4's logs at each cut and downloads them into the flight when `iii
flight-data pull` asks (forwarded by `POST /cli/flight-data/px4-download`),
keeps PX4's clock on UTC and applies the retention. III keeps running after a
flight. Otherwise the Runtime API only reads:

```
/home/iii/ws/flight-data/<profile>/<UTC date>/<flight id>/
    flight.yaml  timeline.jsonl  rosbag/  px4/  logs/<node>/output.log  logs/journal/
```

- Status: once a second the runtime reads the daemon's `flight_data` status
  (`{"command": "flight_data_status"}`: the open flight, the recording, the
  PX4 link, the PX4 logs, the storage and the flight controller reboot) and
  publishes
  it as the `flight_data` domain (`GET /flight-data/status`) together with the
  flights read from the tree, newest first (`GET /flight-data/flights`: start,
  end or cut off, flown or not, takeoffs, airborne time, missions, PX4 logs and
  their state, bag and total size). Closed flights are measured once and again
  only when their folders change. Changes become operator events:
  `flight_data` (flight opened/closed, a disarm held open by a mission or the
  gripper on the cable), `recording`, `px4_logs` (a download holding arming,
  a log pulled, the rotation warning, missing logs, errors), `px4_link` and
  `px4_reboot` (a planned reboot's link loss is info, see above).
- Timeline: `GET /flight-data/flights/{id}/timeline` returns the flight's
  `timeline.jsonl` events and the segments derived from them: ground before the
  first arm, each airborne stretch (takeoff to landing), each mission run and
  each custom operation; a stretch still running in the open flight has no end.
- CLI: `GET /cli/flight-data/status` returns the daemon's object as-is, or
  `{"available": false, "error": ...}`; `flight_data.status` and
  `flight_data.list` are the read-only commands.
- PX4 log refusals: while the log PX4 closed at the last cut downloads
  (`px4_log.blocking`), the daemon refuses boot, start, restart and shutdown
  with `PX4_LOG_DOWNLOAD_IN_PROGRESS` and a message naming the file, progress
  and time left; the runtime commands reject with that message
  (`ErrorCode.CONFLICT`, `details.daemon_code`, `details.px4_log`). The
  runtime itself refuses a mission start (`mission.activate`), a PX4
  parameter baseline apply and with it the flight controller reboot with the
  same kind of message. Flight commands (arm, takeoff, land, Hold) are never
  refused for it, and the back-fill of older logs never blocks.
- Preflight: `storage` is the daemon's `storage.free_bytes` (at least 1 GiB);
  the advisory `flight_recorder` item is the daemon's recording.
- Logs: the runtime's log sources (`GET /logs/sources`, which names the flight
  as `session`) are the open flight's `logs/`: each node's `output.log` and
  the journals, else the newest flight's.

## License

MIT, see [LICENSE](LICENSE).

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
and the rosbag listing). Every other
command, including one added later, is rejected before its handler with
`ErrorCode.PROFILE_RESTRICTED` and `<thing> is not available in the opti_track
profile`. `/identity` and the system domain advertise the profile's
`ProfileCapabilities` so ground control can hide unavailable controls.

Indoors PX4 positions from external vision. The runtime samples the pose
relay's health (`/opti_track/pose_relay/health`) and PX4's estimator fusion
flags at 2 Hz and reports them, with the EKF global origin, as the vehicle's
`external_vision` block. The mission activation preflight there requires local
position, the EKF origin, external-vision fusion of position, height and yaw,
and a healthy pose relay instead of GPS, overview, powerline, pylon, start
geometry and payload evidence.

A mission mode whose installed specification sets
`allow_activate_when_disarmed` (read from the selected catalog entry; anything
unreadable counts as false) may start there from a disarmed aircraft landed
off the cable, and the mission arms it: the preflight then requires "Aircraft
ready to arm" (disarmed, landed, PX4 arming checks passed) instead of "Aircraft
armed and airborne". Other modes, and every mode of the other profiles, start
airborne as before.

On aircraft profiles (`real`, `opti_track`) runtime lifecycle mutations
(boot, start, stop, restart, shutdown, service control) require live fused PX4
state showing the aircraft disarmed and landed; unknown, stale or disputed
state refuses. `GET /clock/status` reports the onboard chrony settledness that
gates arming and mission activation.

## Flight Data

All flight data on the runtime host lives in one tree per runtime profile that
mirrors the ground computer's `flight-data/`:

```
/home/iii/ws/flight-data/<profile>/rosbags/    flight-recorder recordings
/home/iii/ws/flight-data/<profile>/px4-logs/   PX4 flight logs (ULog)
/home/iii/ws/flight-data/<profile>/logs/
```

The profile (`sim`, `hil`, `opti_track`, `real`) is always the runtime's own
profile, never a setting. On the Pi `/home/iii/ws` is the workspace; in the SIM
devcontainer it is the host checkout, so SIM data lands directly in the
checkout's `flight-data/sim/`.

- Recordings: the flight recorder records every flight by itself and reports
  where (`artifact_root`) through its status service. The runtime lists the
  recordings there, or in the profile's `rosbags/` while the recorder does not
  answer, and measures free space there when the recorder does not report it
  (`GET /rosbag/status`, `GET /rosbags`, the `storage` preflight item).
- PX4 logs: the runtime is the only place PX4 logs are fetched from the flight
  controller; `iii px4 log` lists and pulls the staged files. PX4 logs with
  `SDLOG_MODE` 1, so a flight's log closes at disarm. The runtime API's PX4 log
  stager (`api/px4_log_stager.py`) runs on the API's MAVSDK connection beside
  the PX4 clock keeper. It downloads only while the aircraft is disarmed and
  III is stopped (III is the only user of the Pi's Ethernet link to PX4 that a
  download would starve). On entering that state from either side (III stops
  while disarmed, or the aircraft disarms while III is stopped), and once on
  (re)connecting when already in it, it back-syncs: every closed PX4 log that
  is not staged anywhere
  under `flight-data/*/px4-logs/` (same name and size) is downloaded, newest
  first, one at a time (about 35 s for 30 MB), to
  `<profile>/px4-logs/<UTC date>/<UTC start>Z.ulg`, named like
  `iii px4 log pull`. The profile is decided by evidence: a log started since
  this runtime first connected to PX4 is this runtime's profile; an older one
  is the profile whose flight recordings (`*/rosbags/`, by the recording
  directory's start time) started within the log's span, up to the next log's
  start; no or conflicting evidence, and undated logs
  (`undated/log_id<id>_<size>.ulg`), go to `unknown/px4-logs/`. Each decision
  is a `px4_logs` operator event.
- Nothing is downloaded while armed, while III is not stopped (running,
  starting, stopping, or its state unknown), or within 10 s of either changing
  or of connecting. Arming or III starting cancels the download and pauses the
  backlog, which resumes on the next pass. A III start is never held up by a
  download: its command result carries `px4_log_staging` when it cancelled one.
  MAVSDK (v3.17.4) cannot stop a download:
  closing the stream only stops the progress reports while its LogFiles core
  keeps requesting the rest of the log until complete, and PX4 (v1.16) serves
  log data armed or not. The cancelled partial file is moved to
  `<name>.part.cancelled`, watched until PX4 stops sending, and deleted; no new
  download starts meanwhile. A log still growing between two listings (PX4's
  log from boot) is not taken. The stager and the clock keeper share one lock,
  held per listing and per download, so the keeper runs between logs.
  Failures are reported and never end the PX4 connection. Its state
  (including `pending_count` and `staged_count`; `waiting_for_disarm` and
  `waiting_for_iii_stop` while the gate is closed) is the rosbag domain's
  `px4_logs` (`GET /rosbag/status`, the GUI's Flight data page).
- Runtime logs: III's logs are kept per III session in
  `<profile>/logs/<UTC date>/<session id>/` (`session.yaml`, `flights.txt`,
  `journal/{runtime_api,system_daemon}.log`, `<entity>/{process,current}.log`,
  `<entity>/ros/`). The runtime's log sources (`GET /logs/sources`, which also
  names the `session`) are the active session's: the one the daemon reports,
  else the newest session folder of the profile.

## Automatic III Stop After A Flight

Only III depends on the Pi's Ethernet link to PX4 (the runtime API's MAVSDK
link does not count). On `real` and `opti_track` (setting
`III_RUNTIME_AUTO_STOP_AFTER_DISARM`, see `docs/runtime-api-configuration.md`)
the runtime (`api/iii_lifecycle.py`) stops III once a flight is over:

- the aircraft disarms with no mission and no custom operation active
  (reason `auto stop: disarmed`);
- a mission or custom operation active at the disarm ends while the aircraft
  stays disarmed (`auto stop: mission ended while disarmed`,
  `auto stop: custom operation ended while disarmed`).

It waits 5 s and re-checks first (still disarmed, nothing active, III still
running), so the flight recorder closes the last recording as landed. It never
stops while armed, while III is not running or is starting or stopping, while
the mission or custom operation state cannot be read, or on states seen at
startup. The stop is the operator's `runtime.stop` (same mutation gate and
events) with the reason, which the daemon records in the session's
`session.yaml`. Its state is the system domain's `auto_stop` (and `iii_state`),
also in `runtime.status` (`iii system status`), with `auto_stop` operator
events.

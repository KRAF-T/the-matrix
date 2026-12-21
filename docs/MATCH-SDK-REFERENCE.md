# `match_sdk` reference

Public interface for match programs. Import only from `match_sdk` (and the data contracts in
`sensor_foundations.contracts`). Everything below is verified by `tests/python/test_match_sdk.py` and by the
starter/snippets in `examples/`. For a tutorial see the [developer guide](MATCH-DEVELOPER-GUIDE.md).

Conventions: lengths in metres, angles in radians, rates in Hz, times in **simulation seconds** unless named
`wall`. Robot frame: +X forward, +Y left, +Z up, yaw counter-clockwise.

## `MatchRobot(team, *, host='127.0.0.1', command_port=None, camera_port=None, timeout=5.0, token=None, program=None)`

One instance per robot and process. `team` is `'yellow'` or `'blue'`. Defaults: yellow command 8766 /
camera 8765, blue 8767 / 8768. `token` defaults to the `MATRIX_ROBOT_TOKEN` environment variable. Only loopback
is supported. Use as a context manager: `close()` stops the robot.

`program` is an optional `{'name': ..., 'version': ..., 'author': ...}` describing your code. The dashboard shows
it under "programme connecté", for example `mon_robot · Python · v1.2 · par Équipe X`. A missing field falls
back to `MATRIX_PROGRAM_NAME` / `MATRIX_PROGRAM_VERSION` / `MATRIX_PROGRAM_AUTHOR`, then to empty. The name falls back to the
script's name, or to the module's for `python -m`. The language is set by the SDK. Empty fields are not shown. In a supervisor
file, `"yellow_program"` / `"blue_program"` (same keys) set these variables for each team's controller.

### Identity and description

| Member | Type | Meaning |
|---|---|---|
| `team` | `str` | own team |
| `marker_id` | `int` | ArUco ID of this robot's identification plate (simulated: yellow 6, blue 1) |
| `inventory()` | `dict` | `{'cameras': (ids…), 'lidar': bool, 'imu': bool, 'wheel_encoders': bool}` for this robot |
| `camera_calibrations` | `dict[str, CameraCalibration]` | per camera: size, intrinsics, distortion, `parent_frame`, `parent_from_optical` |
| `configuration` | `dict` (copy) | sensor / drivetrain configuration in force (rates, wheel radius, track, ticks/rev…) |
| `imu_mount` | `dict \| None` | IMU position and orientation in `robot_base` |
| `gravity_m_s2` | `float \| None` | gravity used by the IMU model |
| `session_id`, `match_session_id`, `owner_id` | `str` | wire-session, shared match and owner identity (identification, not authentication) |

### Lifecycle

| Call | Returns | Notes |
|---|---|---|
| `ready()` | `MatchStatus` | declare readiness; the clock starts when both programs are ready |
| `wait_started(timeout=30.0, poll_interval=0.05)` | `MatchStatus` | **wall-clock** wait; `TimeoutError` if the other side never becomes ready; `RuntimeError` if the match already ended |
| `status()` | `MatchStatus` | clock, lifecycle and own gripper feedback |
| `last_status` | `MatchStatus \| None` | status carried by the last command response |
| `close()` | – | stop sensor feed, stop the robot, close sockets (idempotent) |

`MatchStatus`: `time_s`, `started`, `ended`, `lifecycle` (`'waiting' | 'running' | 'ended'`), `end_reason`
(`''`, `'duration_elapsed'`, `'controller_ready_timeout'`, `'observer_failure'`), `gripper: GripperState`,
`remaining_s` (property: `100 − time_s`, 0 when ended), `raw` (the response dict). `MATCH_DURATION_S = 100.0`.

### Actuators

| Call | Range | Behaviour |
|---|---|---|
| `drive(forward=0, right=0, turn=0)` | each −1…1 (finite) | normalized chassis request; full scale ≈ 0.35 m/s, 1.6 rad/s; `turn > 0` = CCW. Expires after **0.5 simulated s** |
| `set_wheels(front_left=0, rear_left=0, front_right=0, rear_right=0)` | each −1…1 | independent motors, fraction of max wheel speed (≈ 8.33 rad/s); replaces any `drive`; same watchdog |
| `stop()` | – | clear the drive/wheel request (not the gripper) |
| `gripper(command)` | `'open' 'close' 'lift' 'level1' 'level2' 'level3'` | levels centre the jaws at 55, 165, 275 mm; `lift` = clearance height 282.5 mm |

All actuator calls return the updated `MatchStatus`. They raise `ValueError` for invalid values and
`RuntimeError` when the simulator refuses (`match inactif` before the start or after the end).
`drive` and `set_wheels` are mutually exclusive: the last one wins.

`GripperState`: `height_m`, `target_height_m`, `status` (simulator text such as `ouverte`, `déplacement`,
`levage`, `mors bloqués`, `aucune pierre alignée`), `holding` (**simulator abstraction**, no hardware equivalent).

### Sensors

| Call | Notes |
|---|---|
| `start_sensors() -> SensorCache` | starts (once) a background consumer; recommended |
| `measurements()` | single-consumer iterator of `CameraFrame`, `LidarScan`, `ImuSample`, `WheelEncoderSample`; do not combine with `start_sensors()` |
| `sensor_stream()` | object with `measurements()` / `close()` for custom consumers (does not close the command link) |

`SensorCache` (`from match_sdk import SensorCache`):

| Member | Meaning |
|---|---|
| `latest(sensor_id)` | newest sample or `None`; IDs: `'lidar'`, `'imu'`, `'wheel_encoders'`, camera IDs (`'robot'`, `'lateral'`, `'central'`) |
| `ids()` | sensors seen so far |
| `age_s(sensor_id)` | simulation seconds between the newest sample of *any* sensor and this sensor's newest; `None` if never seen |
| `rate_hz(sensor_id)` | effective rate over the last 32 samples, in simulation time |
| `count(sensor_id)` | samples received |
| `is_stale(sensor_id, max_age_s)` | `True` if never seen or older than the limit |
| `check()` | re-raises the error that ended the feed (connection lost, session change) |
| `error` | that exception, if any |

### Diagnostics

| Call | Notes |
|---|---|
| `transport_timing() -> dict` | wall-clock statistics of the command link since connection, per request kind: `rtt.<action>` (send → reply) and `lock_wait.<action>` (time spent waiting for the connection shared with the sensor poller), each `{n, mean, p50, p95, p99, max}` in milliseconds. Read-only, for logging; it never changes behaviour |

The command socket sets `TCP_NODELAY` (set `MATRIX_TCP_NODELAY=0` to reproduce the old behaviour when measuring).
See [control-loop-stability.md](control-loop-stability.md).

### Experimental hardware laboratory (opt-in)

These entry points belong to the hardware laboratory (`hardware_lab/`, see `hardware_lab/INTEGRATION.md`). They are
**off by default**, have no effect on a standard match and are not part of score or session recording. A
standard configuration refuses them:

| Call | Enabled by | Without the option |
|---|---|---|
| `experimental_hardware_samples()` | `--experimental-range-sensors` + `simulation.experimental_hardware.<team>` | `RuntimeError('experimental hardware sensors disabled')` |
| `gripper('lift_stack')` | `--experimental-stack-gripper[=yellow\|blue]` | `RuntimeError('levage de pile non configuré')` |
| `configuration['experimental_hardware_sensors']` | same as samples; only the requesting team's sensors | key absent |
| `LabRobot`, `RangeSample`, `DepthFrame`, `ContactSample` | the standalone laboratory scene, not a match | not used in a match |

Per-team options (`=yellow`, `=blue`) change only that team's robot. A controller never receives the other team's
experimental configuration or samples (`tests/python/test_hardware_lab_isolation_integration.py`,
`hardware_lab/check_match_sensors.py`).

## Measurement contracts (`sensor_foundations.contracts`)

Every sample has `metadata: Metadata(sensor_id, sequence, acquisition_time_s, frame_id, valid, session_id,
acquisition_monotonic_us, match_session_id, owner_id)`. `sequence` is per sensor and increases by 1: a gap means
dropped samples. `acquisition_time_s` is simulation time. `valid=False` means the sample must not be used.
`(match_session_id, owner_id, sensor_id, sequence)` identifies an observation across the two robots.

| Type | Fields | Units / format |
|---|---|---|
| `CameraFrame` | `camera_id`, `encoding='jpeg'`, `width`, `height`, `calibration_id`, `image: bytes` | JPEG; decode with OpenCV |
| `LidarScan` | `scan_id`, `start_time_s`, `end_time_s`, `distances_m`, `angle_min_rad`, `angle_increment_rad`, `point_time_offsets_s`, `min_range_m`, `max_range_m`, `valid_points`, `intensity` | m, rad, s; point *i* at `angle_min + i·increment`; progressive scan (per-point time offsets) |
| `ImuSample` | `angular_velocity_rad_s (x,y,z)`, `specific_force_m_s2 (x,y,z)` | `imu` frame, x forward, y left, z up; gravity ≈ +9.8 on z when level |
| `WheelEncoderSample` | `wheel_ids`, `cumulative_ticks`, `ticks_per_revolution` | cumulative since start; wheel rotation = `ticks / ticks_per_revolution · 2π` |
| `CameraCalibration` | `width`, `height`, `intrinsic_matrix`, `distortion_model`, `distortion_coefficients`, `parent_frame`, `parent_from_optical` (row-major 4×4) | optical frame +X right, +Y down, +Z forward |

Nominal rates: cameras 30 Hz (Hawkeye profile 10 Hz at 4624×3472), LiDAR 10 Hz, IMU and encoders 100 Hz.
Latency, noise, dropouts and degradations depend on the dynamics/sensor profile. Measured rates are in the
validation report.

## Frame helpers

`team_to_world(point, team)`, `world_to_team(point, team)` (3-tuples, metres), `team_yaw_to_world(yaw, team)`,
`world_yaw_to_team(yaw, team)`. Yellow team frame = world; blue = world rotated by π about +Z.

## Behaviour summary

| Topic | Behaviour |
|---|---|
| Asynchrony | sensors stream independently on a thread; commands are synchronous request/response |
| Clock | frozen until both programs are ready; frames, IMU and encoders are stamped with simulation time |
| Watchdog | motion requests expire after 0.5 simulated s (not advanced while physics is paused) |
| End of match | both robots' commands are zeroed by the simulator; later commands raise `RuntimeError` |
| Disconnect | the robot's request is cleared; the other robot continues; reconnection before the end is allowed |
| Stale / missing data | not hidden: use `age_s`, `is_stale`, `valid`, sequence gaps |
| Not exposed | ground truth, absolute pose, opponent state, evaluation, recording and supervisor channels |

## Wire protocol (backend, informational)

Newline-delimited JSON over loopback TCP; actions `start`, `status`, `drive`, `wheels`, `stop`, `gripper`,
`calibrations`, `sensor_samples`, `encoder_samples`, `clock_sync`, `identify` (program description, sent once at
connection); camera frames and LiDAR use a separate
`EVT5` binary stream. Programs should use the SDK, not the wire format.

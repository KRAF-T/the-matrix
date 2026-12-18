# Match developer guide (experimental, incomplete)

This guide describes the dual-mode interfaces currently implemented on this
draft branch. The simulator is not competition-ready. Direct Godot launches leave local endpoints unauthenticated unless explicitly configured; team tokens do not isolate untrusted same-user processes. The supervisor provides restricted lossless recording profiles; each controller receives its own onboard and lateral cameras, and the complete competition recording workflow is not implemented. See [status and limitations](dual-robot-match-status.md).
The SDK is not a physical hardware driver; validate hardware calibration,
actuator feedback and safety separately.

## Start a match

Install Godot 4 and Python 3.10 or later. The starter and SDK use Python's
standard library; other existing perception examples need NumPy and OpenCV
with ArUco support. From the repository root, start the simulator:

```sh
godot --path . -- --sensor-foundations --dual-robot --clean
```

In two more terminals, run the same program for each side:

```sh
python3 -m examples.match_starter.main --team yellow
python3 -m examples.match_starter.main --team blue
```

To run one yellow controller against an idle blue robot, start Godot with
`--sensor-foundations --dual-idle --clean` instead of `--dual-robot`, then
run only the yellow controller. The blue robot is ready automatically, remains
physical and collidable, and has no command or camera listener in this mode.
Restart the simulator to switch modes or reset the match.

The simulator listens on loopback. Yellow uses command port 8766 and camera
port 8765; blue uses 8767 and 8768. `--command-port=N` and `--stream-port=N`
on Godot select the yellow ports; blue uses command +1 and stream +3. Pass the
matching ports to each starter. An unavailable port causes Godot to exit.
Both controllers must call `ready()`; the clock is frozen until both do. If a
controller disconnects before the start, its readiness is cleared. A running
controller disconnect clears its own drive request. The remaining controller
can continue and a disconnected controller can reconnect. The motion watchdog
expires after 0.5 simulated seconds; it does not advance while physics is
paused. Lossless recording can pause simulation time while its wall-clock deadlines continue. Restart Godot for a new session.

To bound startup, set `simulation.controller_ready_timeout_wall_s` to a positive
number in the sensor configuration. The monotonic wall-clock countdown starts
when the first controller signals readiness; reconnecting does not extend it.
If nobody signals readiness, no countdown starts. On timeout, the match ends at
simulation time zero with `end_reason = "controller_ready_timeout"`. A value
of zero (the default) disables this timeout. `status()` also reports `lifecycle`
(`waiting`, `running`, or `ended`); normal completion reports
`end_reason = "duration_elapsed"`. Only use trusted local processes. Without
controller authentication, a process can connect to either unoccupied port.

## Sensor and actuator basics

Defaults in `sensor_config.json` are simulator assumptions, not validated
hardware measurements: wheel radius 0.042 m, half-track 0.1215 m, half-wheelbase
0.092 m, 1024 encoder ticks per revolution, 100 Hz encoders and IMU, and 10 Hz
progressive LiDAR with 4500 points/s, 0.02–12 m configured range, mounted at
0.39 m. Default encoder order is front-left, rear-left, front-right, rear-right;
use each sample's `wheel_ids`, since configuration can change the order.
The IMU reports angular velocity in rad/s and specific force in m/s². Camera
`robot` defaults to 640×360 at 30 Hz; calibration provides dimensions,
intrinsic matrix, distortion, and parent-from-optical transform. The repository
also defines a provisional 4624×3472, 10 Hz Hawkeye reference profile, but
The blue lateral camera may independently select this profile with
`simulation.blue_cameras.lateral.profile = "hawkeye_reference"`. The yellow
lateral camera uses `simulation.cameras.lateral.profile`. The central camera is hidden by default. Set `simulation.central_camera_owner`
to `yellow` or `blue` to expose it to exactly one team, or `both` to share one
physical acquisition with both. `none` is the default. Shared observations have
owner `shared`; each team's stream retains its own wire-session ID. Sharing
requires dual mode, not `--dual-idle`. In dual mode the optional
`simulation.blue_lidar` object can set `hz`, `enabled`, `random_seed`, and an
`overrides` object with the LiDAR parameters; omitted settings inherit the
yellow configuration. `simulation.blue_dynamics_overrides` can override the
`drivetrain`, `encoder`, and `imu` effect dictionaries; `blue_sensors` can set
`encoder_hz`, `imu_hz`, `encoders_enabled`, and `imu_enabled`. Optional
`blue_encoder_random_seed` and `blue_imu_random_seed` select independent random
streams. `simulation.blue_cameras` accepts per-camera `hz`, `enabled`,
`noise_seed`, `profile`, `resolution_px`, and `jpeg_quality` for `lateral` and
`robot`; unspecified settings inherit from yellow. Blue controllers receive
their effective sensor rates, camera settings and LiDAR settings.
The simulator's gripper
provides `open`, `close`, `lift`, and `level1` through `level3`; `status()`
returns simulated height, target height, state, and holding indication.

## Coordinates

World uses a right-handed frame with +X along Godot −Z, +Y along Godot −X,
and +Z up. Robot base uses +X forward, +Y left, +Z up. Positive yaw rotates
counterclockwise about +Z. Camera optical coordinates are +X right, +Y down,
+Z forward; use the camera calibration for its full mounting transform. The
team frame for yellow equals world; blue rotates 180° about +Z. It is not a
reflection. For example blue team point `(0.5, 0.2, 0)` maps to world
`(-0.5, -0.2, 0)`, and team heading zero maps to world heading π. Use
`team_to_world`, `world_to_team`, `team_yaw_to_world`, and `world_yaw_to_team`
from `match_sdk`; points are metres and yaw is radians.

## Experimental SDK reference

`MatchRobot(team, *, host='127.0.0.1', command_port=None, camera_port=None, timeout=5.0, token=None)`
connects and loads calibration. Team is `yellow` or `blue`; camera transport
currently accepts only loopback. Socket failures raise `OSError` or
`ConnectionError`; invalid arguments raise `ValueError` and simulator errors
raise `RuntimeError`. Use it as a context manager for stop and cleanup.

- `inventory() -> dict`: configured camera IDs and enabled LiDAR, IMU and encoder flags.
- `camera_calibrations`, `session_id`, `match_session_id` and `owner_id`: camera calibrations, wire-stream session, shared match session and assigned owner. The last two are empty for legacy single-robot mode.
- `ready() -> dict`: signal readiness. `wait_started(timeout=30.0, poll_interval=0.05) -> dict` uses wall-clock seconds and raises `TimeoutError` if the other side does not become ready.
- `status() -> dict`: simulation `time` in seconds, `started`, `ended`, own `ready`, and own `gripper` feedback.
- `drive(forward=0.0, right=0.0, turn=0.0) -> None`: finite normalized chassis velocity requests in `[-1, 1]`; refresh within 0.5 simulated seconds. This is not direct wheel, motor or PWM control.
- `stop() -> dict`: clear this robot's drive request.
- `gripper(command) -> dict`: issue one of the gripper commands above during an active match.
- `measurements() -> iterator`: a single-consumer stream of `CameraFrame`, `LidarScan`, `ImuSample`, and `WheelEncoderSample` contracts from `sensor_foundations.contracts`. Each has `metadata` with sequence, sensor ID, acquisition time and frame ID. In dual mode, `match_session_id` is shared by the two robots and `owner_id` is `yellow` or `blue`; `(match_session_id, owner_id, sensor_id, sequence)` identifies an observation. A central camera assigned exclusively to one team uses that team's owner ID;
when shared by both, its owner is `shared`. The older `session_id` remains the wire-stream ID and differs for blue; older recordings may have empty match and owner fields. These identities are not authentication. Times use the simulation clock; delivery can be delayed or dropped, so check age and sequence gaps. The camera receiver uses a bounded queue and exposes its dropped packet count as `robot.source.dropped_packets`.
- `close() -> None`: stop receiving and attempt to stop the robot; also called on context-manager exit.

`examples/match_starter/main.py` is an executable finite-state starting point.
The SDK does not yet provide every required calibration, a complete inventory,
independently configured sensors, full measurement ownership identities, or a
complete suite of perception tutorials. Camera and LiDAR acquisition can be
unavailable in headless mode; stop safely if the measurements needed by your
strategy are stale. Ground truth is for evaluation and must not be used by a
match controller.

Existing single-robot session recordings can be inspected with
`python3 sensor_session.py inspect SESSION` and replayed with
`ReplaySensorSource` from `sensor_foundations.recording`. This is not a complete
or lossless dual-match recorder. Follow the existing `README.md` for legacy
single-robot modes, logging, and sensor tools.

## Experimental two-robot diagnostic capture

This command occupies both controller ports and starts idle robots; it cannot
record two independently running match programs. It always marks the result
**incomplete**, because this diagnostic capture does not use the supervisor completion barrier. Start Godot in dual sensor mode first, then run:

```sh
python3 sensor_match_session.py capture /tmp/dual-debug --seconds 10
python3 sensor_match_session.py replay /tmp/dual-debug --owner blue --sensor imu
python3 sensor_match_session.py validate /tmp/dual-debug
```

The target directory must not exist. Use `--command-port` and `--camera-port`
for non-default yellow ports. `validate` exits nonzero for these incomplete
captures, even if the data present passes checksum checks. Headless Godot does
not produce camera images. Rendering and transport may drop observations; a
zero receiver-drop count does not prove complete delivery.

For existing perception code, select one owner explicitly:

```python
from sensor_foundations.match_recording import MatchReplaySource

source = MatchReplaySource('/tmp/dual-debug', owners=['blue'])
for measurement in source.measurements():
    print(measurement.metadata.sensor_id, measurement.metadata.sequence)
source.close()
```

`source.calibrations` contains that owner's camera calibrations. Multi-owner
analysis can use `observations()`, whose results include `owner`,
`match_session_id`, and the original `measurement`, and `events()` for
lifecycle and actuator events. Replay verifies stored checksums, but permits
incomplete captures: call `validate_match_recording` and inspect its errors
before drawing completeness conclusions. The format separates match, owner,
sensor and sequence identities, maps each owner to its current wire-session
ID, and stores JPEGs as SQLite blobs. It has no ground-truth recording channel.
These checksums detect accidental corruption; they do not authenticate a source.

## Experimental process supervisor

Run `python3 match_supervisor.py examples/match_starter/supervisor.json` from
the repository root. The JSON file supplies each controller as an argument array;
no shell is used. Change `mode` to `idle` to run yellow against an idle blue
robot, or `scripted` for the legacy scripted opponent. The same program can be
listed for both sides. Each controller receives `MATRIX_TEAM`,
`MATRIX_COMMAND_PORT` and `MATRIX_CAMERA_PORT` in its environment; command-line
arguments can still be used by programs that do not read them. The starter
accepts both forms. Its strategy stops after two simulated seconds, while the
simulator continues to 100 seconds.

The launcher starts a fresh Godot process for every invocation and monitors a
separate, read-only lifecycle endpoint. It outputs lifecycle transitions as JSON
lines. `startup_timeout_wall_s` bounds simulator and controller startup;
`match_timeout_wall_s` starts once the match is running. A nonzero controller
exit, simulator failure or timeout ends the run and terminates the launched
process groups. A controller that exits successfully may finish its strategy
before the clock ends; the other robot can continue. On normal match end the
launcher terminates remaining child processes. If you interrupt the launcher,
it also cleans up its children. The optional `fixed_fps` is a Godot test setting,
not a real-time guarantee.

The local status endpoint has a per-launch nonce to avoid accidentally
connecting to a different process occupying the port. It has no reset or drive
command. The supervisor enables per-team controller and camera tokens by default;
set `controller_auth` to `false` only for older controllers that lack token
support. Each controller receives only its own `MATRIX_ROBOT_TOKEN`. The SDK and
`SimulationConnection` use it automatically, or accept `token=` explicitly.
Direct Godot launches preserve legacy unauthenticated behavior unless started
with `--controller-auth` and two distinct 32–256 character tokens in
`MATRIX_YELLOW_TOKEN` and `MATRIX_BLUE_TOKEN`. For diagnostic capture, provide
both variables to `sensor_match_session.py`. Do not put tokens in configuration
files or logs. A wrong or missing token is rejected before measurements, status,
commands or camera data are returned; an unauthenticated connection times out
after five wall-clock seconds.

These are loopback bearer capabilities, not OS isolation: same-user processes
may inspect environment variables or interfere with sockets. The supervisor
nonce can also be visible locally. They are not encrypted over the transport.
Use trusted local programs or separate OS isolation for adversarial code. This
supervisor supports competing controllers and the restricted recording profiles below.

The shared-camera relay keeps at most one waiting image for the blue stream.
If that stream falls behind, the newest image replaces the waiting image and
blue `status()["shared_camera_overwrites"]` increases. Sequence gaps also
indicate missed observations. This real-time fan-out does not provide lossless
recording or guaranteed delivery, and the counter can include frames acquired
before the camera client connects. Diagnostic dual capture stores the shared
image once under `owner="shared"`; it remains explicitly incomplete.

### Observer for running controllers

The supervisor can capture a **best-effort diagnostic** stream without taking
either controller port. Add `"observation_path": "/tmp/new-observations"` to
its JSON configuration; the path must not exist. The file contains both
controllers' accepted motion and gripper commands, periodically sampled gripper
feedback, lifecycle events, and their IMU, encoder and LiDAR measurements. It
currently excludes all camera images. Use `sensor_match_session.py replay` or
`MatchReplaySource` as above. The session is always marked incomplete.

The simulator retains at most 1,024 queued observations, dropping the oldest
when full. The recorded `source_dropped` value counts queue overwrites observed
by the supervisor. It does not account for every possible terminal or network
loss and is not a completion barrier. The observer never grants controllers
access to the opponent's private data; the supervisor endpoint is intended only
for a trusted launcher and its nonce does not provide same-user OS isolation.

### Lossless nonvisual profile

The supervisor also has a limited completion-barrier profile for dual headless
matches **with every camera disabled**. For example, copy `examples/match_starter/supervisor.json`, set
`headless` to `true`, and add:

```json
{
  "sensor_config": "res://examples/configs/dual-nonvisual-lossless.json",
  "observation_path": "/tmp/new-lossless-nonvisual-session",
  "lossless_nonvisual": true
}
```

Merge these keys into the supervisor configuration; the destination directory
must not exist. At the queue high-water mark Godot pauses simulated physics
until the observer drains enough data. A stalled observer has 30 wall-clock
seconds to make room; a disconnect, overflow or timeout ends the match with
`observer_failure` and prevents a complete session. The usual motion watchdog
uses simulation time and therefore does not advance while physics is paused.
The supervisor's `match_timeout_wall_s` still uses wall time, so allow enough
for slow disk or sensor processing.

At normal termination the simulator supplies scheduled per-owner sensor counts
and produced per-owner event counts. The recorder marks the nonvisual session
complete only if the match ID, counts and sequences agree and no source drops
were reported. Reconcile with `python3 sensor_match_session.py validate PATH`.
Intentional encoder sample drops produce gaps and prevent completion. This
profile does **not** capture cameras.


### Lossless five-camera profile

For graphical dual matches, merge these keys into a supervisor configuration:

```json
{
  "headless": false,
  "sensor_config": "res://examples/configs/dual-camera-lossless.json",
  "observation_path": "/tmp/new-lossless-camera-session",
  "lossless_cameras": true
}
```

The destination must not exist. This example enables both private cameras per
robot and a shared central camera, rendered and recorded once as owner `shared`.
The stored JPEGs preserve the encoded frames produced by Godot; JPEG itself is
lossy image compression. IMU, encoder and LiDAR delivery latencies must each be between 0 and 1 simulated second inclusive.
Do not combine `lossless_cameras` and `lossless_nonvisual`. Validate a finished
session with `python3 sensor_match_session.py validate /tmp/new-lossless-camera-session`.

The simulator pauses while scheduled camera renders complete or the observation
queue is under pressure. Encoded camera queue data is capped at 96 MiB and
individual JPEGs at 8 MiB; exceeding a limit fails the match rather than
claiming completion. It resumes below the queue thresholds and a 30-second wall
clock stall deadline applies. A camera viewer disconnect does not cancel the
recording capture; losing the trusted observer ends the match as incomplete.
These are queue bounds, not a bound on total process memory. Allow enough
`match_timeout_wall_s` for the rendering and storage workload. The full-match
test used five 1920×1440 cameras at 2 Hz and latencies up to 0.9 seconds. Higher rates, reference 4624×3472 resolution and peak memory remain unmeasured. See
[recording checks](dual-recording-validation.md).


Set latencies in the sensor configuration, for example:

```json
{
  "simulation": {
    "dynamics_overrides": {"imu": {"latency_s": 0.9}, "encoder": {"latency_s": 0.8}},
    "lidar": {"profile": "ideal", "overrides": {"latency_s": 0.7}},
    "blue_dynamics_overrides": {"imu": {"latency_s": 0.6}, "encoder": {"latency_s": 0.5}},
    "blue_lidar": {"overrides": {"latency_s": 0.4}}
  }
}
```

Merge these fields into a complete sensor configuration; blue inherits yellow
settings unless overridden. For either lossless profile, measurements acquired before match end but due for
delivery afterwards are drained to the recorder after physics stops, before
the completion barrier. Controllers do not receive those samples early. Their
original acquisition times are retained; this terminal drain does not simulate
additional match time. The 1-second latency limit keeps pending acquisitions
bounded. Larger or invalid latencies are rejected at startup.

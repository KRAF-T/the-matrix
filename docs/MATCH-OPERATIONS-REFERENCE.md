# Match operations reference: supervisor, authentication, recording and replay

This page is the detailed reference for running and recording matches. For the SDK and first steps read the [developer guide](MATCH-DEVELOPER-GUIDE.md) and the [SDK reference](MATCH-SDK-REFERENCE.md). Sensor configuration keys (blue overrides, latencies, camera profiles) are listed at the end.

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


## Loop timing (`simulation.loop_timing`)

```json
{"simulation": {"loop_timing": {"bridge_physics_poll": true, "isolate_camera_draws": true, "dashboard_hz": 30}}}
```

| Key | Default | Effect |
|---|---|---|
| `bridge_physics_poll` | `true` | robot bridges also read their sockets in the physics step (not only once per rendered frame); motion commands go to a bounded queue (8, latest wins) applied at the next physics step |
| `isolate_camera_draws` | `true` | camera captures render the camera viewports only (main window inactive during the forced draw), one shared draw per physics step for both teams |
| `dashboard_hz` | `0` (= every frame) | caps the main-window (3D view + dashboard) redraw rate; vsync is then disabled so physics is not throttled by the display |

Command-line overrides: `--bridge-physics-poll=0|1`, `--isolate-camera-draws=0|1`, `--dashboard-hz=N`; `--perf-log=<file>`
writes per-second loop timings (frame, physics, draws, bridge service, command queue age). None of these change
sensor rates, camera content or robot speeds. Measurements: [control-loop-stability.md](control-loop-stability.md).

## Sensor configuration keys (dual mode)

The central camera is hidden unless `simulation.central_camera_owner` is `yellow`, `blue`, `both` or `per_team`
(`both` shares one physical acquisition; observations have owner `shared`; **`per_team`** gives each team its own
`central` camera, no shared acquisition: the blue one is rendered by the second mast camera, internal name
`central_blue`, served to the blue program under the SDK ID `central` with calibration ID `sim_central_blue_…`; see
[dual-team-sensor-symmetry.md](dual-team-sensor-symmetry.md)). Optional blue overrides inherit the yellow
settings: `simulation.blue_cameras` (per camera `hz`, `enabled`, `noise_seed`, `profile`, `resolution_px`,
`jpeg_quality` for `lateral` and `robot`, and `central` in `per_team` mode), `blue_lidar` (`hz`, `enabled`, `random_seed`, `overrides`),
`blue_dynamics_overrides` (`drivetrain`, `encoder`, `imu`), `blue_sensors` (`encoder_hz`, `imu_hz`,
`encoders_enabled`, `imu_enabled`), `blue_encoder_random_seed`, `blue_imu_random_seed`. The provisional
4624×3472 10 Hz `hawkeye_reference` camera profile can be selected per camera with `profile`.

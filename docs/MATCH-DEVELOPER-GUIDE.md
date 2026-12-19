# Match developer guide

Write, run and debug your own match program against the simulator **without touching Godot**. A program is an
ordinary Python process that uses the public `match_sdk` package: it reads sensors and commands motors and the
gripper, exactly as it would on the robot. Two programs (one per team) play against each other in two
independent processes.

> Status: the simulator is a development tool, not a competition referee. Physical values are provisional
> simulator assumptions (see [limitations](#limitations-and-differences-with-the-real-robot)). The score is **not**
> evaluated yet.

Contents: [Install](#1-install) · [Run a match](#2-run-a-match) · [Architecture](#3-architecture) ·
[Sensors and actuators](#4-sensors-and-actuators) · [Frames and conventions](#5-frames-and-conventions) ·
[Using the SDK](#6-using-the-sdk) · [Mecanum control](#7-mecanum-control) · [Images, LiDAR, IMU/encoders](#8-sensors-in-practice) ·
[Match lifecycle](#9-match-lifecycle) · [Two programs](#10-two-independent-programs) · [Dashboard](#11-dashboard) ·
[Record, replay, debug](#12-recording-replay-and-debugging) · [Examples](#13-example-programs) ·
[Limitations](#limitations-and-differences-with-the-real-robot)

The complete API is in the [SDK reference](MATCH-SDK-REFERENCE.md); supervisor, authentication and recording
details are in the [operations reference](MATCH-OPERATIONS-REFERENCE.md).

## 1. Install

Prerequisites: **Godot 4.x** on your `PATH` (tested with 4.7.1), **Python 3.10+**, a graphical session
(cameras need a renderer; headless Godot has no camera images).

```sh
git clone https://github.com/KRAF-T/the-matrix && cd the-matrix
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt                # OpenCV + NumPy: needed by the reference program and camera processing
godot --headless --path . --import             # first run only: import assets
python3 -m unittest discover -s tests/python   # sanity check (some tests skip without a running simulator)
```

The SDK, the starter and the snippets use only the Python standard library. All commands below are run from the
repository root.

## 2. Run a match

**Easiest: the supervisor** starts a fresh Godot and both programs, wires ports and tokens, and stops everything.

```sh
python3 match_supervisor.py examples/match_starter/supervisor.json
```

Edit that JSON to choose programs, e.g. `"yellow": [".venv/bin/python", "-m", "examples.reference_match.main"]`.
Useful keys: `"headless": false` (needed for cameras), `"dashboard": true` (see [Dashboard](#11-dashboard)), `"hold_after_match": true` (keep the window open on a partial end-of-match score screen, Enter quits),
`"mode": "idle"` (your yellow program against an idle blue robot, for development), `"match_timeout_wall_s"`.
Each program receives `MATRIX_TEAM`, `MATRIX_COMMAND_PORT`, `MATRIX_CAMERA_PORT` and a private
`MATRIX_ROBOT_TOKEN` in its environment; the SDK reads them automatically.

**By hand** (three terminals):

```sh
godot --path . -- --sensor-foundations --dual-robot --clean --dashboard     # terminal 1
python3 -m examples.match_starter.main --team yellow                         # terminal 2
python3 -m examples.match_starter.main --team blue                           # terminal 3
```

Single-program development: use `--dual-idle` instead of `--dual-robot` and run only the yellow program; the
blue robot is physical, ready and motionless. Restart Godot to reset a match. Default ports: yellow command
8766 / camera 8765, blue command 8767 / camera 8768 (loopback only). The clock stays frozen until **both**
programs have called `ready()`.

## 3. Architecture

```
  your program (process A)        your program (process B)
        │ match_sdk                      │ match_sdk
        ▼                                ▼
  command TCP 8766 / camera TCP 8765   command TCP 8767 / camera TCP 8768        ← per-team, token-gated
        └───────────────┬────────────────┘
                 Godot simulator
   physics · drivetrain model · sensor models (camera/LiDAR/IMU/encoders) · gripper · match clock
        │ read-only taps                        │ trusted supervisor endpoint
        ▼                                        ▼
   dashboard (optional)                 match_supervisor.py → recording / replay
```

* `match_sdk/` is the **public interface**: `MatchRobot`, `SensorCache`, frame helpers. Programs import nothing
  else from the simulator. Under it, `sensor_foundations/simulation.py` is the *simulation backend* (TCP/JSON +
  camera stream). A future hardware backend would implement the same `MatchRobot` surface; no hardware driver
  exists yet.
* The SDK exposes **no ground truth**: no absolute pose, no opponent position, no evaluation or truth channel.
  `tests/python/test_autonomy_ground_truth_audit.py` enforces this for the reference program.
* Programs cannot read the opponent's private data; authentication tokens stop accidental cross-talk, but are
  not OS isolation (see the operations reference).

## 4. Sensors and actuators

Identical for both teams: every program sees the same IDs (`robot`, `lateral`, `central`, `lidar`, `imu`,
`wheel_encoders`), each fed by **its own team's** instance of the sensor. Inventory, ownership and the geometry of
the mounts (the lateral mounts are 180°-rotated equivalents, the two central cameras are mirror images on the one
mast) are in [dual-team-sensor-symmetry.md](dual-team-sensor-symmetry.md).

| Item | ID | Rate (nominal) | Data | Notes |
|---|---|---|---|---|
| On-board camera | `robot` | 30 Hz | JPEG 640×360 | on the robot, frame `robot_base`, ≈0.226 m high, 0.103 m ahead of the centre |
| Lateral camera | `lateral` | 30 Hz | JPEG 640×360 | one per team, fixed to the table (frame `world`); see its calibration |
| Central camera | `central` | 30 Hz | JPEG 640×360 | on the central mast (frame `world`). With `central_camera_owner: "per_team"` (demo profile) **each team gets its own** (yellow: mast camera; blue: the second mast camera, internal name `central_blue`). Legacy values: hidden by default (`none`), one team (`yellow`/`blue`), or **shared** (`both`: one acquisition for both teams) |
| LiDAR | `lidar` | 10 Hz | 450 points/scan (4500 pts/s), 0.02–12 m | 360° progressive scan, 0.39 m above the table |
| IMU | `imu` | 100 Hz | gyro rad/s + specific force m/s² | frame `imu` (x forward, y left, z up) |
| Wheel encoders | `wheel_encoders` | 100 Hz | cumulative ticks, 1024/rev | order FL, RL, FR, RR (use `wheel_ids`) |
| 4 Mecanum motors | – | – | `drive()` or `set_wheels()` | 0.042 m wheels |
| Gripper | – | – | `gripper()` + feedback | `open`, `close`, `lift`, `level1..3` |

Hawkeye-class cameras can be configured at 4624×3472 (16 MP, 10 Hz) with the `hawkeye_reference` profile
(`examples/configs/hawkeye-16mp.json`); this is **experimental** (see limitations). Actual rates, resolutions and
degradations depend on the configuration: always read `robot.inventory()`, `robot.camera_calibrations`,
`robot.configuration` and `SensorCache.rate_hz()`.

## 5. Frames and conventions

* **Robot base**: +X forward, +Y left, +Z up; positive yaw = counter-clockwise seen from above.
* **World**: right-handed, centre-origin, metres; +X = away from the audience, +Y towards the yellow side.
  **Team frame**: equals world for yellow, rotated by 180° about Z for blue (a rotation, not a mirror). A
  strategy written in the team frame plays both sides unchanged. `team_to_world`, `world_to_team`,
  `team_yaw_to_world`, `world_yaw_to_team` convert (metres, radians).
* **Camera optical frame**: +X right, +Y down, +Z forward; `CameraCalibration.parent_from_optical` is the
  row-major 4×4 transform to `parent_frame` (`robot_base` or `world`).
* **LiDAR**: angle of point *i* is `angle_min_rad + i·angle_increment_rad` (CCW positive, 0 = forward; the
  nominal increment is negative). The `lidar` frame equals the robot frame unless a mount rotation is configured.
* **Timestamps**: `metadata.acquisition_time_s` is **simulation** time in seconds (not wall time) and keeps
  advancing correctly if the simulation runs slower than real time. Deliveries can be delayed, reordered by
  sensor or dropped: use `age_s` and sequence gaps; never subtract acquisition times from wall-clock times.
* **Start pose** (yellow, team frame): (0, 1.16 m), heading +90°, *facing the table edge* in the throne room.
  Back away before rotating: motion into a wall is blocked while encoders still count the commanded rotation.

## 6. Using the SDK

```python
from match_sdk import MatchRobot

with MatchRobot('yellow') as robot:          # ports/token come from MATRIX_* variables, else defaults
    robot.ready()                            # tell the simulator you are ready
    robot.wait_started(timeout=60)           # wall-clock wait for the other program; TimeoutError if absent
    sensors = robot.start_sensors()          # background cache of the latest sample of every sensor
    while True:
        status = robot.status()              # simulation time, remaining time, gripper feedback
        if status.ended or status.remaining_s < 1.0:
            break
        scan = sensors.latest('lidar')       # None until the first scan arrives
        robot.drive(forward=0.3)             # renew at least every 0.5 simulated seconds
        time.sleep(0.05)
    robot.stop()
```

Key behaviours:

* **Asynchronous sensors.** `start_sensors()` consumes the stream on a thread. `latest(id)` never blocks;
  `age_s(id)`, `rate_hz(id)`, `is_stale(id, max_age_s)` and `check()` (re-raises a feed failure) describe health.
  Alternatively iterate `robot.measurements()` yourself (single consumer; do not mix with `start_sensors()`).
* **Command watchdog.** `drive`, `set_wheels` expire after 0.5 *simulated* seconds. A program that crashes or
  disconnects leaves its robot stopped; the other program continues.
* **Errors.** `ValueError` bad arguments; `RuntimeError` simulator refusal (e.g. `match inactif` before start or
  after the end); `OSError`/`ConnectionError` connection lost; `TimeoutError` start wait. Handle them, then `stop()`.
* **Stale data.** Sensors can be delayed (up to 1 s in lossless profiles), dropped or invalid
  (`metadata.valid`, `LidarScan.valid_points`). Check ages before trusting data; stop safely when critical
  sensors are stale (the reference program does).

## 7. Mecanum control

Two equivalent levels, both normalized to −1…1:

* `drive(forward, right, turn)`: chassis request. `forward` > 0 ahead, `right` > 0 strafes right, `turn` > 0
  rotates counter-clockwise (left). Full scale ≈ 0.35 m/s and 1.6 rad/s; combined requests are limited together.
* `set_wheels(front_left, rear_left, front_right, rear_right)`: independent motors, fraction of the maximum
  wheel speed (≈ 8.33 rad/s at the wheel). Positive rolls the wheel forward.

| Motion | FL | RL | FR | RR |
|---|---|---|---|---|
| forward | + | + | + | + |
| strafe right | + | − | − | + |
| rotate left (CCW) | − | − | + | + |

These patterns are verified by the starter (`examples/match_starter`). Wheel order everywhere is FL, RL, FR, RR.
The motor model includes gain, delay, acceleration limits, slip and collision stall depending on the dynamics
profile; ask for `robot.configuration` to see the active parameters.

## 8. Sensors in practice

Runnable, single-purpose scripts live in `examples/sdk_snippets/` (run with the simulator up, e.g. through the
supervisor in `"mode": "idle"`, or by hand with `--dual-idle`):

| Script | Shows |
|---|---|
| `camera.py` | wait for a frame of each camera, save the JPEG, decode with OpenCV, print calibration |
| `lidar.py` | convert a scan to x/y points in the robot frame, nearest obstacle, ASCII map |
| `imu_encoders.py` | integrate gyro and encoder kinematics, compare heading estimates |
| `motors.py` | forward/back/strafe/rotate/diagonal with `drive`, single and opposed wheels with `set_wheels` |
| `gripper.py` | every gripper command and its feedback |
| `lifecycle.py` | ready/start, clock, remaining time, safe stop, error handling |

```sh
python3 -m examples.sdk_snippets.lidar --team yellow
python3 -m examples.sdk_snippets.camera --out /tmp/frames
```

**Images.** `CameraFrame.image` is a JPEG byte string; decode with `cv2.imdecode`. `calibration` gives
intrinsics and distortion. Image pipelines should work on the latest frame and drop the rest (the receiver
queue is bounded and may drop packets: `robot.source.dropped_packets`).

**LiDAR.** Use `valid_points` to skip returns that are absent, out of range or in a blind sector; the scan is
progressive (`point_time_offsets_s`), so a fast-moving robot distorts it. The dashboard draws exactly the
delivered scan, including simulated degradations.

**IMU and encoders.** The IMU gives angular rate and specific force (gravity ≈ +9.8 m/s² on z when level).
Encoders accumulate *commanded wheel rotation* even when the body is blocked, so they overestimate motion
against walls; the gyro does not. Fuse both (see `autonomy/estimator.py`). The IMU alone cannot see every
translational slip.

## 9. Match lifecycle

`waiting` → both programs `ready()` → `running` (100 s of simulated time) → `ended`
(`end_reason = "duration_elapsed"`, or `controller_ready_timeout`, `observer_failure`). `status()` returns
`MatchStatus(time_s, started, ended, lifecycle, end_reason, gripper, remaining_s)`. At the end the simulator
zeroes both robots' commands: **motors stop automatically**. Programs should still stop their own motion about
1 s before the end and treat `ended` as the signal to exit. Disconnection of one program never stops the other.

## 10. Two independent programs

Run the same program twice with different `--team`, or two different programs; each process opens its own
`MatchRobot`. They share only the simulator clock (and the central camera only in the legacy `both` mode; the
`per_team` profile shares no sensor). Ready-to-run demo, the same starter for both teams, six cameras, dashboard:

```sh
python3 match_supervisor.py examples/match_starter/supervisor-symmetric.json
```

Example with the reference program (needs OpenCV/NumPy):

```sh
python3 match_supervisor.py my-supervisor.json   # "yellow"/"blue": [".venv/bin/python","-m","examples.reference_match.main"]
```

The reference strategy is written once in the **team frame** and parametrized by team (`autonomy/program.py`,
`ControllerConfig.team`): the LiDAR landmarks and world-camera fixes are converted, everything else is shared.

## 11. Dashboard

Start Godot with `--dashboard` (supervisor: `"dashboard": true`, `"headless": false`). A top bar shows both
scores (currently “—”, *score non évalué*), the official countdown on simulated time with the match state and
the two program connections. Each team has a side panel with **LiDAR** (point cloud, rings, distances, valid /
invalid counts, rate and age), **motors** (four wheels: command, encoder-measured speed, direction, active /
stopped / saturated, gripper state), **IMU/odometry** (raw measures, encoder-based estimate, clearly marked
simulator diagnostics) and **cameras** (on-board, lateral and, with `per_team`, central thumbnails: the frame shown is the last one *captured* by the simulator, and the text
also gives the last frame *delivered* to your program, with a loss count; click to enlarge). With `per_team` the six
cameras are grouped by team (three per panel); in the legacy shared modes the central camera is shown once, with its
delivery per team. At 1280×720 all six (or five) cameras fit without scrolling. **F1** hides everything, **F2** shows the field only,
**Esc** closes a zoomed camera; sections fold individually. Widgets only read the data delivered to the
programs and never alter it. Details and the scoring audit: [dashboard.md](dashboard.md).

## 12. Recording, replay and debugging

* Reference program: `--log FILE` writes a JSONL decision log (state machine, estimates, vision, LiDAR clusters).
* `autonomy.run` (evaluation tooling, not for match programs) records sensor sessions and ground-truth metrics;
  `python3 -m autonomy.replay` replays a recorded session offline.
* Supervisor recordings (`observation_path`, lossless profiles) capture both robots' commands and sensors;
  replay with `sensor_match_session.py replay|validate` or `MatchReplaySource`. Details, sizes and limits:
  [operations reference](MATCH-OPERATIONS-REFERENCE.md).
* Debug tips: run with `"mode": "idle"`; print `sensors.age_s()` / `rate_hz()`; compare encoder and gyro headings
  to detect blocked motion; use the dashboard to see what the robot *measures*.

## 13. Example programs

* **Starter** `examples/match_starter/main.py`: waits for the start, reads every sensor, tests backward, forward,
  lateral and rotation moves against encoder/gyro expectations, drives each motor alone, cycles the gripper,
  handles time and stops. It prints PASS/FAIL per interface and exits nonzero on failure. Verified for both
  teams: 11/11 checks (see the [validation report](validation/REPORT.md)).
* **Reference autonomous match** `examples/reference_match/main.py` (`autonomy/`): odometry + gyro + LiDAR
  landmarks estimator, ArUco camera processing, LiDAR obstacle tracking, motion control, a state machine
  (departure, target selection, alignment, grasp, lift, transport, release, return, safe stop) and one stone
  manipulation. It is a **baseline, not an optimal or competition strategy**; slip-heavy conditions are known
  failures (`docs/perception-driven-match.md`).

## Limitations and differences with the real robot

* No score: the simulator has no scoring system; the dashboard says so. No competition rules are implemented.
* All geometry, masses, ranges and noise are provisional simulator assumptions, not hardware measurements.
* Encoders count commanded rotation when blocked; there is no motor current, torque or battery model.
* The gripper `holding` flag is a simulator abstraction; a real robot needs its own presence sensing.
* The command channel is a loopback TCP link with 0.5 s watchdog, unlike a real motor controller.
* Hawkeye 16 MP (4624×3472) streams are experimental; the validated configurations are listed in the
  validation report. Camera rendering, JPEG encoding and bounded queues can drop or delay frames.
* Same-user processes are not isolated from each other (tokens are capabilities, not sandboxing).
* No hardware backend exists; only the SDK separation is prepared.
* In dual mode the evaluation/ground-truth channel is unavailable; use the single-robot `autonomy.run` for metrics.

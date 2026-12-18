# PERCEPTION-DRIVEN-MATCH-001: sensor-only autonomous match baseline

This is the first autonomous match program that decides only from what a physical
robot could know. In a 100 s simulated match, the yellow robot leaves its throne
room, finds the top stone of a quarry with its onboard camera, aligns the gripper
visually, grasps and lifts the stone, and carries it to the central construction
wall. It then puts the stone down, releases it and drives back fully inside the throne room.

It is an experimental baseline. It is not an optimised strategy and it computes no official score.

## Quick start

All commands run from the repository root. They need Godot 4.7 on `PATH` and a
Python with OpenCV ≥ 4.7 (`cv2.aruco.ArucoDetector`) and NumPy, for example the
project `.venv`.

```sh
# one match (launches its own headless Godot on ports 9766/9765, ~105 s wall)
python -m autonomy.run --config autonomy/configs/stage_a.json --out runs/a0 --launch-godot
python -m autonomy.run --config autonomy/configs/stage_b.json --out runs/b0 --seed 3 --launch-godot

# whole validation matrix (sequential, ~30 min) and its table
python -m autonomy.matrix --out runs/matrix
python -m autonomy.matrix --out runs/matrix --report

# video + contact sheet of a run (estimated pose, debug-only truth, ArUco, LiDAR, FSM, gripper, timer)
python -m autonomy.visualize runs/matrix/stage_b_s0 --out runs/media/stage_b_s0.mp4

# offline perception replay (no simulator)
python -m autonomy.replay runs/matrix/stage_b_s0/session

# tests
python -m unittest discover -s tests/python
AUTONOMY_REPLAY_SESSION=runs/matrix/stage_b_s0/session python -m unittest tests.python.test_autonomy_replay
```

Use `--command-port/--stream-port` to run beside another simulator. Without
`--launch-godot`, start Godot yourself:

```sh
godot --headless --path . -- --sensor-foundations --clean --evaluation \
  --sensor-config=<run>/sim_config.json --command-port=9766 --stream-port=9765
```

`--evaluation` only feeds the separate ground-truth probe used for metrics. With
`--no-evaluation`, the controller runs exactly the same way, and only the metrics are lost.

Each run directory contains:

| File | Content |
|---|---|
| `run_config.json`, `sim_config.json` | Exact configuration and seed |
| `session/` | Raw sensor recording: all cameras, encoders, IMU, LiDAR, calibrations. Replayable with `ReplaySensorSource` |
| `controller.jsonl` | Estimated trajectory with σ, FSM transitions, commands, gripper feedback, vision detections with corners, LiDAR clusters and tracks, landmark fixes, holds, failures |
| `evaluation/ground_truth.jsonl` | **Separate** ground truth at 20 Hz: robot, opponent, all stones. Written by a different TCP client |
| `summary.json` | What the controller believes happened, plus timing and processing cost |
| `metrics.json` | Evaluation against ground truth (see "Metrics") |
| `godot.log` | Simulator output |

## Architecture (`autonomy/`)

| Module | Role | Physical robot equivalent |
|---|---|---|
| `acquisition.py` | Background pump over `SimulationSensorSource` (or any source with the same interface). Fault injection (drop, delay, camera occlusion) for Stage C | Sensor drivers |
| `interface.py` | `RobotInterface`: the controller's only access to the simulator. Allows `start`, `drive`, `stop`, `gripper`, `status`, `clock_sync`. **Refuses** `evaluation` and `camera_truth`, and fails if a response leaks `odometry`, `evaluation` or `camera_truth` | Motor and actuator board |
| `odometry.py` | Mecanum odometry from cumulative ticks (gaps, wrap-around, non-monotonic samples) and wheel-consistency residual | Wheel encoders |
| `imu.py` | Gyro yaw rate in the base frame (mount rotation), bias estimated while stationary. No accelerometer integration | IMU |
| `estimator.py` | Complementary fusion (heading 95 % gyro and 5 % odometry; translation from wheels rotated by the fused heading). Encoder/IMU disagreement detector (slip). Zero-velocity update (ZUPT). Uncertainty model with confidence levels `good`, `degraded` and `lost`. Gated absolute fixes. Pose history for timestamped queries | — |
| `vision.py` | ArUco ID 13 detection (OpenCV), IPPE pose with both solutions, rejection of ambiguous cases, stone hypotheses (centre, long-axis orientation, level, face), column grouping, robust medians. Beacon localizer for robot tags (implemented, disabled: see limitations) | Onboard camera |
| `lidar.py` | Invalid-return filtering, blind sectors, per-point timestamps (each point uses the pose at its own time), self-box exclusion, table mask, clustering, tracking with confirmation, motion-dependent stopping zone, landmark localizer (fixed beacon masts) | 2D LiDAR |
| `control.py` | Closed-loop pose controller on the estimated pose: straight, lateral, rotation and combined moves. Trapezoidal deceleration, settling and acceleration limits | Motion controller |
| `manipulation.py` | Gripper sequencing with explicit feedback (height, target, status, holding) and timeouts | Gripper controller |
| `strategy.py` | FSM, supervisor, plan geometry | — |
| `controller.py` | Main loop at 50 Hz: drain sensors, estimate, perceive, step the FSM, send one command per tick, log | — |
| `field.py` | Static map: table, yellow zones from `table.svg`, quarries from the scene, robot and stone footprints, fixed LiDAR landmarks | Static map |
| `recording.py` | Asynchronous session recorder and JSONL log | — |
| `evaluation.py`, `run.py`, `matrix.py`, `visualize.py` | **Evaluation-only** tooling: ground-truth probe, metrics, harness, video | — |
| `replay.py` | Offline perception regression from a recorded session | — |

### Ground-truth separation

The controller is given a `RobotInterface` and a sensor source, never a
`SimulationConnection`. Ground truth is read only by `GroundTruthProbe`
(`evaluation.py`). The probe opens its own connection, writes to
`evaluation/ground_truth.jsonl`, and is imported only by `run.py`.
`tests/python/test_autonomy_ground_truth_audit.py` checks statically (AST) that no
runtime module:

- imports `evaluation`, `matrix`, `visualize` or the simulator client;
- names `world_truth`, `GroundTruthProbe` or `evaluation_state`;
- touches a `connection`;
- uses the request strings `evaluation` or `camera_truth`.

It also checks at runtime that the interface refuses those requests and leaked
response keys.

The controller uses only this prior knowledge: the known start pose, the table
dimensions, the static map (zones, quarry positions, fixed beacon masts), the
robot geometry and the sensor calibrations.

The simulator's `odometry` field and `evaluation` are never used. Calibrating the
LiDAR landmark model (see below) used ground truth **offline**, to check the
geometric model of the mast faces. Nothing is tuned on true poses at run time.

### Estimation

- **Heading.** Gyro yaw rate minus bias is integrated over each odometry interval,
  by interpolating the IMU history. The fused increment is 0.95·gyro + 0.05·odometry.
  If IMU data is missing for more than 0.15 s, the estimator falls back to
  odometry heading (counted as `gyro_fallbacks`).
- **Gyro bias.** Estimated during INIT, while the robot is stationary. A
  zero-velocity update refines the bias and freezes the heading, but only while
  zero velocity is *commanded* and the wheels show no net motion over 0.3 s.
  Wheel stillness alone cannot tell a stopped robot from a slow rotation below
  encoder resolution. An earlier version without the command gate cost 2° of
  heading during slow visual alignment.
- **Slip.** If |ω_odom − ω_gyro| > 0.2 rad/s for 0.15 s, the estimator flags slip
  and increases the uncertainty. This detects rotational slip only. Pure
  translational slip, such as a mecanum strafe losing traction, is not observable
  from wheels and gyro. It is covered only by the uncertainty growth model and by
  absolute fixes.
- **Uncertainty.** σ_xy combines a systematic part (2 % of travel, plus 6 % of
  lateral travel, plus σ_yaw × distance, plus a slip penalty) with a random walk.
  Confidence is `good` when σ_xy < 4 cm, `degraded` up to 8 cm, and `lost` above.
- **Absolute fixes.** The LiDAR beam height (0.39 m) does not see borders or
  stones. It sees the two fixed camera-beacon masts outside the table. Clusters
  matching a mast within a 3σ gate give a fix:
  - With one mast, the fix is **range-only**: the perpendicular component depends
    on our heading error and is not applied.
  - With two masts, it is a full position fix plus a weak heading fix.

  The centroid of the visible points is corrected with an axis-aligned box model.
  Checked offline against ground truth in Stage B, the residual bias is below
  3 mm and the scatter is about 6–9 mm.
- **What a stone detection does not do.** It never updates the robot pose (stones
  move, and ID 13 is repeated on every stone). The robot ID 6 tag seen from the
  fixed cameras would give absolute fixes. That path is implemented in
  `BeaconLocalizer`, but at 640×360 the tag is about 9 px wide, below the 18 px
  threshold, so it is disabled by default.

### Vision

The robot camera's frames are processed at 30 Hz:

1. ArUco DICT_4X4_50 detection with subpixel corners.
2. `solvePnPGeneric(IPPE_SQUARE)` for the 80 mm marker. Both solutions are kept.
3. Each solution is transformed to `robot_base` with the calibration and
   classified as a vertical side face (|n_z| < 0.35) or a top face (n_z > 0.85).
   Other solutions are discarded.
4. If two solutions are consistent, have similar reprojection error (ratio < 1.5)
   and their normals differ by more than 8°, the detection is reported as
   `ambiguous`. It still says that a marker exists at that height, which is used
   to know which stone is on top. It is never used for a stone pose or for
   gripper alignment.
5. Stone centre = marker centre − 55.2 mm × face normal. The long axis is
   perpendicular to the normal. The level comes from the height (55, 165 or
   275 mm, within 3 cm).
6. Observations are timestamped at frame acquisition. They are put in world
   coordinates with the estimated pose *at that time*, grouped into columns, and
   summarised by medians.

Stone hypotheses come from geometry only: the repeated ID is never treated as an
identity. Missed detections are handled by observation windows, waiting up to
3 windows, then lateral re-observation, then the next quarry.

A quarry is accepted only if the pose of the **highest level seen** is
measurable. The strategy never falls back to a lower stone that is under
another one. This happened once during development, when level 3 was seen only as
ambiguous; it is now a regression test.

### LiDAR

- Each point is transformed with the estimated pose at its own timestamp.
- Returns that are invalid, below minimum range or in a blind sector are dropped.
  So are returns inside the robot/gripper/carried-stone box, and returns outside
  the table minus 3 cm. Points outside the table are kept only for landmark
  matching.
- Points are clustered with a 6 cm gap, then tracked. A track is confirmed after
  2 scans and forgotten after 3 missed scans.
- **Stopping zone**: footprint + 8 cm margin + v·0.35 s + v²/(2·0.8 m/s²) in the
  direction of motion. A rotation sweeps the circumscribed disc. Obstacles are
  inflated by 15 cm, because the 0.39 m beam sees only an opponent's mast, not
  its body.
- A motion that **moves away** from an obstacle is never blocked by it, so the
  robot can always back out.
- **Policy**: stop and wait. If the path is still blocked after 8 s, give up the
  current goal (RETURN). If RETURN is also blocked for 8 s, go to SAFE_STOP.

### FSM

`INIT → DEPARTURE → TARGET_SELECTION → APPROACH → ALIGNMENT → GRASP → LIFT → TRANSPORT → RELEASE → RETURN`,
plus `SAFE_STOP`.

| State | Exit condition (sensor-based) | Timeout, retries |
|---|---|---|
| INIT | Encoder and IMU samples fresh; 0.5 s gyro bias | 3 s |
| DEPARTURE | Back off 16 cm, rotate to −90° | 12 s |
| TARGET_SELECTION | Observation pose at 0.55 m; 0.6 s window; column with measurable top stone | 12 s, 2 lateral re-observations, then next quarry |
| APPROACH | Stand-off 0.40 m in front of the selected face | 12 s |
| ALIGNMENT | Measure the stone in the robot frame (lateral, distance, relative yaw); correct; final straight approach to 0.25 m with the measured centre on the gripper axis | 18 s, 5 iterations |
| GRASP | Gripper `close` until status `pierre saisie` | 4 s, 2 attempts (back off and re-align) |
| LIFT | Gripper height reaches lift | 5 s |
| TRANSPORT | Back off; visual check that the stack top level decreased; drive to the drop pose | 15 s |
| RELEASE | Level 1, open; estimated placement logged | 8 s |
| RETURN | Arrival pose (0, 1.32, −90°) fully inside the throne room | 20 s |

The supervisor runs every tick, before the state logic:

- **Match end.** At 98 s, stop. At 78 s, go to RETURN whatever the state.
- **Stale encoders or IMU** (more than 0.25 s): hold, then SAFE_STOP after 2 s.
- **Localization `lost`:** hold, then SAFE_STOP after 3 s.
- **`degraded` confidence:** speed is reduced.
- **LiDAR obstacle:** hold, as described above.

State timeouts are frozen during holds.

### Actuator feedback: what is simulated and what would replace it

| Signal used | Source in simulation | Status | Hardware replacement |
|---|---|---|---|
| Gripper height / target height | `gripper.height` from the bridge | Abstraction of the lift encoder | Lift motor encoder or limit switches |
| Gripper status (`fermeture`, `pierre saisie`, `mors bloqués`, `levage bloqué`, …) | Bridge string | Abstraction of jaw and lift controller state | Servo position and current, end-stop switches |
| `holding` | Bridge boolean | **Perfect simulated abstraction** | Presence sensor in the jaws (IR or ToF break-beam, or microswitch), or jaw-closure position (a closed jaw on 320 mm means a stone is there) |
| Grasp confirmation, alternative | Stack top level decreases after backing off (camera) | Uses only real sensors | Same |
| Match clock and start | `time`, `started`, `ended` from the bridge | Equivalent to a start cord and a local timer | Start cord and onboard timer |

The default policy `simulated_holding` relies on `holding`. The policy
`jaw_and_vision` uses only the gripper status and the visual stack check. Both
signals are logged in every run, so the two can be compared. Before hardware, at
least one physical presence sensor is needed (see recommendations).

### Placement criterion

Eurobot 2027 rules (`docs/official/Eurobot-2027`): a stone counts for a
construction zone if all or part of its vertical projection is inside the zone,
and an element still controlled by a robot at the end does not count.
Arrival gives 10 points if the robot is fully inside its area and 5 points if
partially inside.

The evaluation reports geometric facts only. It checks whether the grasped stone
(tracked from the grasp) ends up resting on the table (z ≈ 55 mm) with its
footprint overlapping (or fully inside) a yellow construction zone, and whether
the final robot footprint is fully or partially inside the throne room. It
computes **no official score**: stacking rules, the Graal, opponent interactions
and referee decisions are out of scope.

## Metrics

`evaluation.compute_metrics` reports:

- position and heading error: mean, max with time and state, and final;
- the fraction of time the error is within 2σ (consistency of the uncertainty);
- error of the selected stone estimate against the true stone;
- alignment just before grasp: true forward and lateral offset of the stone in the
  gripper frame, and yaw;
- grasp and placement success, the zone and fully-inside flag, and the placement
  estimate error;
- arrival;
- collision stall events and opponent minimum distance;
- completion time and per-state durations;
- first failure, classified as `<kind>_failure_in_<STATE>`. The kind is one of
  `localization`, `sensor`, `obstacle`, `perception`, `alignment`, `grasp`,
  `lift`, `timeout` or `time` (the return deadline);
- processing cost: ArUco, decode, LiDAR, estimator, strategy, bridge round-trip
  and tick.

RESULTS_PLACEHOLDER

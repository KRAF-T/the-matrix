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
  3 mm and the scatter is about 6–9 mm. Successive fixes share the same geometry,
  so their errors are correlated. The posterior σ_xy is therefore never allowed
  below 8 mm.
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
| ALIGNMENT | Measure the stone in the robot frame (lateral, distance). Relative yaw fuses vision with the map. Correct until lateral ≤ 1.5 mm, yaw ≤ 1.5° and distance within 1 cm, then apply the residual yaw and approach to 0.25 m with the measured centre on the gripper axis | 18 s, 5 iterations |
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

## Validation report

The matrix ran on commit `4f62835`: `python -m autonomy.matrix --out runs/matrix`,
16 real-time matches with Godot 4.7.1 headless on an Apple M3 Pro. Other
simulations shared the machine.

The commits after it change only evaluation tooling (`visualize.py`) and
documentation.

Recordings are not committed: they take about 400 MB per run. Regenerate them
with the commands above.

| Stage | Profile | Runs | Full success (grasp + placement + full arrival) | Notes |
|---|---|---|---|---|
| A | ideal sensors and dynamics | 3 (seeds 0–2) | **3/3** | 32–34 s, first-attempt grasps, error ≤ 10 mm |
| B | nominal imperfections | 5 (seeds 0–4) | **4/5** | 39–56 s. 4/5 needed the second grasp attempt. Seed 2 placed its stone but ended only partially inside the throne room (see failure analysis) |
| C | moving opponent, contested quarry first | 2 | **2/2** | Falls back to the second quarry; min. opponent distance 0.30 m; 5–6 obstacle holds per match |
| C | onboard camera occluded 6–22 s | 1 | **1/1** | Detects the obstructed view, waits, then completes |
| C | IMU delayed 8–12 s, encoders lost from 30 s | 1 | 0/1, **safe** | Grasps, then SAFE_STOP 2.3 s after encoder loss, still holding the stone |
| C | traction 0.5 patch on the route | 2 | 0/2, **stops, but late** | Unobserved translational slip: real error 27–40 cm while σ ≈ 8–9 cm, then `lost`, then SAFE_STOP |
| C | stress profile (large slip, 4 % encoder drops, stress LiDAR) | 2 | 0/2 | Seed 0: departure time-out after obstacle holds, then return. Seed 1: 46 cm error, then `lost`, then SAFE_STOP |

### Run table

| run | class | grasp | placed | zone | arrival | t_done | pos_mean_mm | pos_max_mm | yaw_max_deg | 2sigma | stone_err_mm | align_lat_mm | align_fwd_mm | collisions | opp_min_m | tick_ms | first_failure |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| stage_a_s0 | success | True | True | wall_centre | full | 32.8 | 4.0 | 8.2 | 0.37 | 100 | 7.6 | -1.4 | 4.5 | 0 | 0.65 | 15.3 | - |
| stage_a_s1 | success | True | True | wall_centre | full | 32.8 | 6.8 | 10.1 | 0.79 | 100 | 11.7 | -0.5 | 0.9 | 0 | 0.65 | 12.3 | - |
| stage_a_s2 | success | True | True | wall_centre | full | 33.7 | 3.1 | 6.2 | 0.23 | 100 | 5.4 | 1.4 | 1.0 | 0 | 0.65 | 11.6 | - |
| stage_b_s0 | success | True | True | wall_centre | full | 51.0 | 7.5 | 30.5 | 0.68 | 100 | 11.3 | 3.1 | 0.3 | 0 | 0.62 | 12.5 | - |
| stage_b_s1 | success | True | True | wall_centre | full | 38.7 | 7.4 | 31.0 | 0.46 | 100 | 26.4 | -0.6 | 0.2 | 0 | 0.62 | 12.2 | - |
| stage_b_s2 | arrival_miss | True | True | wall_centre | partial | 43.5 | 14.3 | 68.1 | 0.41 | 77 | 9.8 | -3.3 | 8.5 | 0 | 0.63 | 13.7 | - |
| stage_b_s3 | success | True | True | wall_centre | full | 53.7 | 8.4 | 29.3 | 0.44 | 95 | 5.6 | -4.2 | 2.1 | 0 | 0.61 | 11.8 | - |
| stage_b_s4 | success | True | True | wall_centre | full | 56.0 | 7.6 | 20.2 | 0.74 | 100 | 4.7 | -4.9 | 6.4 | 0 | 0.62 | 12.1 | - |
| stage_c_camera_occlusion_s0 | success | True | True | wall_centre | full | 45.2 | 9.7 | 39.2 | 0.84 | 91 | 6.6 | 1.8 | 0.5 | 0 | 0.60 | 13.4 | - |
| stage_c_opponent_s0 | success | True | True | wall_centre | full | 58.2 | 7.2 | 26.4 | 0.64 | 100 | 8.0 | -1.3 | 7.3 | 0 | 0.30 | 13.9 | - |
| stage_c_opponent_s1 | success | True | True | wall_centre | full | 73.3 | 10.5 | 34.8 | 0.40 | 82 | 5.4 | -3.4 | 3.5 | 0 | 0.30 | 14.0 | - |
| stage_c_sensor_loss_s0 | sensor_failure_in_TRANSPORT | True | False | - | no | 32.3 | 12.7 | 24.1 | 0.43 | 63 | 3.9 | 0.6 | 7.0 | 0 | 0.61 | 11.8 | held 2.0s: encoders stale (2.2666666666666018) |
| stage_c_stress_s0 | timeout_failure_in_DEPARTURE | False | False | - | partial | 19.5 | 46.5 | 130.4 | 1.45 | 23 | - | - | - | 0 | 0.62 | 11.0 | DEPARTURE exceeded 12.0s |
| stage_c_stress_s1 | localization_failure_in_TARGET_SELECTION | False | False | - | no | 26.1 | 397.7 | 461.0 | 0.82 | 8 | - | - | - | 0 | 0.62 | 11.6 | held 3.0s: sigma_xy=0.082 sigma_yaw=0.006 |
| stage_c_traction_s0 | localization_failure_in_TARGET_SELECTION | False | False | - | no | 20.6 | 160.5 | 270.9 | 1.41 | 22 | - | - | - | 0 | 0.49 | 11.3 | held 3.0s: sigma_xy=0.092 sigma_yaw=0.005 |
| stage_c_traction_s1 | localization_failure_in_TARGET_SELECTION | False | False | - | no | 24.4 | 354.6 | 404.4 | 1.83 | 3 | - | - | - | 0 | 0.49 | 11.3 | held 3.0s: sigma_xy=0.082 sigma_yaw=0.005 |

Columns:

- `pos_*` and `yaw_max`: estimated vs true robot pose over the match.
- `2sigma`: % of samples where the true error is ≤ 2σ_xy.
- `stone_err`: selected stone estimate vs truth.
- `align_*`: true stone offset in the gripper frame just before the grasp.
- `collisions`: simulator collision-stall events.
- `tick`: mean controller loop time.

The placement column is purely geometric. In every successful run, the grasped
stone rests fully inside `wall_centre`. The controller's own placement estimate
was within 2–24 mm of the truth.

### What worked

- **Ideal sequence (Stage A).** Departure, visual target selection, approach,
  visual alignment, grasp, lift, transport, placement and return all work from
  sensors only. Pose error stays below 10 mm, the stone estimate is within 5–12 mm,
  and the true lateral offset at the grasp is under 1.5 mm.
- **Nominal (Stage B).**
  - Mean pose error is 7–14 mm and maximum 20–31 mm, apart from the seed 2
    blockage below.
  - Heading error stays under 0.75°.
  - The uncertainty is consistent: the true error is within 2σ in 95–100 % of
    samples (77 % in seed 2).
- **Opponent and occlusion.** LiDAR stop-and-wait holds, the fallback quarry, and
  waiting on an obstructed camera all behave as designed.
- **Ground truth.** It is used only by the separate probe. The audit tests pass.
- **Processing cost** (mean, all runs):
  - ArUco 2.1 ms per robot frame, JPEG decode 0.6 ms, LiDAR 0.56 ms per scan;
  - estimator below 0.05 ms per sample, strategy 0.36 ms;
  - bridge round-trip 9.5 ms;
  - loop tick 12.5 ms against a 20 ms target.

  The maximum tick reached 533 ms in one run, during target selection: about
  1400 buffered observations are grouped and projected at once. It did not cause
  a failure, but it should be bounded (see recommendations).

### Failures and their diagnosis

- **`stage_b_s2`: arrival_miss.** The robot ends partially inside the throne room
  (true y = 1.254 m against a target of 1.32 m).
  - The scripted opponent had pushed a stone from the back central quarry to
    (0.03, 1.12), on our return path.
  - The robot reverses into the throne room. The stone is invisible to the LiDAR,
    whose beam is at 0.39 m above stones 0.11 m high. It is also behind the
    forward-looking camera.
  - The robot pushed the stone to y = 1.46 and stalled against it. The wheels kept
    turning at creep speed, so odometry recorded about 6 cm of motion that did not
    happen, while σ_xy was 1.3 cm. Landmark fixes then pulled the estimate back to
    the truth within about 25 s, but by then the FSM had already stopped.
  - The full chain is visible in `docs/media/stage_b_s2.mp4` and `.png`.
  - Remedies (not implemented):
    - enter the throne room facing forward so the camera sees the path, or add a
      low rear proximity sensor;
    - keep servoing on the arrival pose until match end instead of stopping;
    - add stall detection from motor current.
- **`stage_c_traction_*`, `stage_c_stress_s1`: localization_failure.**
  - The wheels slip in translation (traction 0.5, or the stress profile) with no
    rotation disagreement, so the slip detector cannot fire. The uncertainty model
    (2 % + 6 % lateral) underestimates the error by a factor of 3–5.
  - Once σ_xy passes 8 cm, the robot holds for 3 s and goes to SAFE_STOP. By then
    it is already 27–46 cm from where it believes it is.
  - This is the main open problem: see SENSOR-LAB-001 item 1.
  - See `docs/media/stage_c_traction_s0.mp4`.
- **`stage_c_stress_s0`: timeout in DEPARTURE.** The opponent passed near during
  the in-place rotation, which triggered the rotation-sweep obstacle zone (about
  5 s of holds). Heavy slip then kept the position controller from settling
  within the 12 s budget. The robot returned safely, partially inside the throne
  room.
- **`stage_c_sensor_loss_s0`: sensor_failure (expected).**
  - During the IMU delay, the estimator falls back to wheel heading. The FSM
    reports `imu_degraded` and keeps going at reduced speed.
  - On encoder loss there is no translation estimate. The robot holds, then goes
    to SAFE_STOP 2.3 s later, with the stone still in the gripper. Under the rules
    it does not count.

### Bugs found and fixed during validation

These are recorded because they show what the diagnostics catch.

- **Over-tight localization thresholds.** The first version declared localization
  `lost` while the true error was 6–11 mm. The uncertainty model was split into a
  systematic part and a random part.
- **Grasp on the wrong stone.** When level 3 was seen only as an IPPE-ambiguous
  marker, selection picked level 2. That stone is under level 3, so the grasp
  would have been impossible.
- **Zero-velocity update during slow rotation.** ZUPT fired while the robot was
  rotating slowly during alignment and cost 2° of heading. It is now gated on a
  commanded stop.
- **Biased LiDAR landmark fixes.** The fixes pulled the pose by about 1 cm, and
  single-mast fixes moved it perpendicular to the range direction. Fixed with the
  face model and range-only fixes.
- **Overconfident sigma after fixes.** Stage A error was within 2σ only 39–65 % of
  the time. Fixed with the 8 mm floor.
- **Yaw tolerance.** Relaxing it to 3° produced `mors bloqués`. Alignment now
  fuses vision with the map prior.
- **IMU latency.** A 0.3 s IMU latency was treated as a total sensor loss.
- **Retry budget.** The state timeout was not reset between bounded retries, so
  the fallback quarry was never tried.

### Offline replay

`python -m autonomy.replay runs/matrix/stage_b_s1/session` replays encoders, IMU,
LiDAR and the onboard camera through the same perception code.

- On that run, 3000 frames gave 12 955 ID-13 detections (755 ambiguous). There
  were 184 landmark fixes, and the final replayed pose was (−0.009, 1.308, −90.2°),
  against a true pose of (−0.011, 1.303, −90.1°).
- The replay digest is deterministic. `tests/python/test_autonomy_replay.py`
  checks this on a synthetic session always, and on a real session when
  `AUTONOMY_REPLAY_SESSION` is set.

### Tests

| Command | Result |
|---|---|
| `python -m unittest discover -s tests/python` | 69 tests, all pass (14 opt-in integration tests skipped) |
| `python tests/run_godot_regressions.py` | 36 passed, 0 failed |
| `AUTONOMY_REPLAY_SESSION=… python -m unittest tests.python.test_autonomy_replay` | Pass |

The new tests are:

- `test_autonomy_perception.py`:
  - odometry, gyro and estimator (slip, fallback, ZUPT, fixes);
  - field geometry;
  - LiDAR clustering, blocking, self and table masks, landmark model;
  - ArUco on synthetic projections (pose, level, orientation, ambiguity, view
    obstruction).
- `test_autonomy_ground_truth_audit.py`: AST audit plus interface refusal tests.
- `test_autonomy_replay.py`.

### Media

- `docs/media/stage_b_s1.mp4` and `.png`: representative nominal success.
- `docs/media/stage_b_s2.mp4` and `.png`: diagnostic failure (stone pushed into
  the return path).
- `docs/media/stage_c_traction_s0.mp4` and `.png`: unobserved-slip localization
  failure.


## Limitations

- **Translational slip is not observable.** The wheels and the gyro detect
  rotational slip. They cannot see the whole robot sliding or wheels spinning
  equally in a straight line.
  - In `stage_c_traction` and `stage_c_stress` the real position error reaches
    27–46 cm, while σ_xy stays around 8–9 cm. The estimate is then overconfident.
  - The robot does stop: `lost` confidence leads to a hold, then SAFE_STOP. But it
    stops at the wrong place, and it believes it is somewhere else.
  - With few landmark matches, the absolute fixes cannot recover such errors: the
    3σ gate rejects the true match once the error is larger than the believed σ.
- **Few absolute references.**
  - Two masts, about 9 mm of scatter, and 1–3 LiDAR points per cluster at
    1.8–2.8 m.
  - With only the central mast visible, the fix is range-only.
  - The fixed-camera robot tag is too small at 640×360 to be used.
  - The mat fiducials (IDs 20–23) are not used.
- **Alignment accuracy.**
  - The 320 mm stone fits between the jaws with about 3 mm of clearance per side,
    so the robot must face it within about 1°. The simulator's own grasp check
    accepts 5.7°, but the jaws collide before that.
  - One 80 mm marker at 0.40 m gives the face-normal yaw to only about 2–4° in
    nominal camera conditions. The error is correlated over a stationary window,
    so the median does not remove it.
  - The alignment therefore fuses the vision yaw with the quarry orientation from
    the static map plus the gyro heading (weight 0.97 on the map). It falls back
    to vision alone if the two disagree by more than 10°, meaning the stone was
    moved. A moved stone would therefore be grasped with the noisier vision yaw;
    no run exercised that path.
  - The final 15 cm are driven blind on odometry. The camera does not see the
    stone inside the jaws.
  - A previous attempt that relaxed the yaw tolerance to 3° caused
    `mors bloqués`: 2 of the first 5 validation runs failed that way.
- **One plan.** One quarry (with a fallback in the opponent scenario), one drop
  wall, one arrival pose. There is no scoring optimisation and no stacking. The
  drop wall is reached through the area the opponent pushes stones into.
- **Simulated actuator feedback.** `holding` and the gripper status strings are
  perfect simulator abstractions.
- **Simulator behaviour.**
  - Real time only (no step API), so every run takes about 105 s of wall time and
    timing depends on machine load. Other simulations were running on the same
    machine during validation.
  - The drive command expires after 0.5 s.
  - The opponent follows a scripted path and pushes stones into `wall_back`.
- **Replay** checks perception and estimation on recorded inputs only. It does not
  validate closed-loop behaviour: a different controller would have driven a
  different trajectory.
- **No simulator change** was needed or made.

## Recommendations for SENSOR-LAB-001 (prioritised)

1. **Measure translational slip on the real base.** Mecanum strafing and
   acceleration on the real mat, and the scale and lateral factors, feed the
   uncertainty model (today 2 % + 6 % of lateral travel, with no data behind it).
   Add an independent translation sensor (optical-flow or mouse odometry pod, or
   free-wheel encoders). That is the only way to see the failure mode of the
   `traction` and `stress` runs.
2. **Gripper presence sensor and jaw position.**
   - A break-beam or ToF sensor in the jaws, and jaw position or current.
   - This replaces the `holding` abstraction, and lets the `jaw_and_vision`
     policy become the default.
   - Validate the current/position signature of `mors bloqués` against a real
     stall.
3. **Characterise the gyro.** Measure bias stability over 100 s, scale-factor error
   (the stress profile's error is consistent with about 2 % scale), and the
   temperature effect. Then check that the zero-velocity update keeps the heading
   within 0.5° over a match.
4. **Absolute localization source.** In order of expected value:
   - fixed beacon supports at a known height for the LiDAR, with at least three in
     view;
   - the robot tag seen by a higher-resolution fixed camera (the Hawkeye profile),
     about 25 px or more;
   - mat fiducials seen from the onboard camera.

   Measure the LiDAR point scatter on the real beacons at 1–3 m.
5. **Onboard camera calibration and latency.** Measure intrinsics, the mount
   (8° tilt), and the exposure-to-timestamp latency. Every stone position is
   projected with the pose *at frame time*, so a latency error becomes a position
   error while moving. Record real ArUco ambiguity rates at 0.3–0.6 m for the
   80 mm marker.
6. **LiDAR on the real table.** Characterise the blind sectors caused by the
   robot's own structure, the minimum range, and the returns from the opponent's
   mast and body at 0.39 m. Then decide whether the 15 cm obstacle inflation and
   the stopping-zone constants hold.
7. **Bound the controller's processing time.** Target selection groups and
   projects about 1400 buffered observations in a single tick, and in one run the
   tick reached about 0.5 s. Cap the buffer, or process it incrementally, before
   moving to embedded hardware.
8. **Recording format.** Keep the session recorder and the `controller.jsonl`
   events identical on hardware, so that `autonomy.replay` and `visualize` work on
   real logs unchanged.


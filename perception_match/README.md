# Perception-driven match (experimental)

This sensor-only prototype implements wheel/IMU localization, ArUco perception,
LiDAR obstacle checks, waypoint control and a single-stone finite-state strategy.
It uses known initial poses and field geometry; controllers do not request
simulator evaluation or camera truth. The legacy match program is unchanged.
Results, gaps and zone assumptions are in [the validation report](../docs/perception-driven-match-validation.md).

An ideal two-robot run completed the sensor-based sequence at 45.22 s. A separate
snapshot found both dropped stone footprints inside approximate wall rectangles
inferred from the simulator texture and both robot mesh projections inside the
provisional arrival rectangles. These checks do not establish an official score.
Nominal and stress runs failed for the yellow robot; blue uses simplified ideal
models even under those profiles, so its completion is not a robustness result.

## Run

Start the simulator from the repository root:

```sh
godot --path . -- --sensor-foundations --dual-robot --evaluation --sensor-config=res://perception_match/config/dual_ideal.json --command-port=29866 --stream-port=29865
```

In separate terminals, start blue first and yellow second (use Python with
NumPy and OpenCV ArUco):

```sh
python3 -m perception_match.run --side blue --port 29867 --camera-port 29868 --log /tmp/dual-blue.jsonl --start-match
python3 -m perception_match.run --side yellow --port 29866 --camera-port 29865 --log /tmp/dual-yellow.jsonl --start-match
```

The controllers stop at their arrival waypoints; Godot continues to 100 s.
Both controllers must pass `--start-match` to signal readiness; the shared clock starts after both signals. Evaluation and lossless recording commands are disabled on both dual-mode controller endpoints. Add `--record /tmp/blue-session` or `--record /tmp/yellow-session`
for live sensor sessions. They remain explicitly incomplete: this live recorder
has no lossless barrier and observations can be dropped. `python3 sensor_session.py
inspect /tmp/yellow-session` inspects a session; `ReplaySensorSource` supports
perception regression, not validation of a new closed-loop trajectory.

## Limits

The second robot has independent encoder, IMU, progressive LiDAR and onboard
camera streams. Its drivetrain, encoder and IMU use the configured effects with
separate state and random streams. Both LiDARs apply the configured blind sectors and degradation independently, and both robots use a common collision routine. Broader dual collision scenarios remain to be validated. Its recording completeness and replay
have not been validated. Simulated gripper holding feedback is perfect and is
not validated hardware behavior.

The localizer assumes time-ordered samples; its uncertainty is heuristic, and
translation slip may be invisible to the gyro. Camera detections do not identify
individual stones or localize the robot. The short occlusion tracker assumes a
stationary target and is unvalidated for displaced stones. A rotationally
ambiguous pose can supply a position only when its translations agree, but its
orientation remains ambiguous. LiDAR points are not deskewed or transformed for
sensor mounting. The stopping zone is not a complete safety system. The model
and calibration are provisional; this is not a competition-ready strategy.

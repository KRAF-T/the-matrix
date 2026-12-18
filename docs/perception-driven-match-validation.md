# Perception-driven match: experimental validation

This report describes the original research baseline, not a validated competition controller. For subsequent branch changes and outstanding gaps, see [dual-robot match status](dual-robot-match-status.md). The live
controller uses sensor contracts, known start poses and field configuration; it
does not call simulator evaluation or camera-truth commands. Evaluation snapshots
are obtained separately after both controllers have disconnected. The legacy
match demonstration remains unchanged. Gripper `holding` is perfect simulated
feedback and would require physical sensing and independent validation.

## Trials

- Ideal two-robot run, seed 0, cameras 10 Hz: both controllers detected a stone,
  reported holding it, transported and released it, and stopped at their estimated
  arrival waypoints at 45.22 s. See `validation/results/perception-dual-corrected-ideal`.
  The separately acquired evaluation at 45.39 s places the robot centres at
  Godot X -1.31260 m and +1.31239 m and the moved stones at (-0.62509, +0.01231)
  and (+0.62355, -0.01221) m in X/Z. Both entire axis-aligned bounding boxes
  of the stone footprints are inside the central-wall rectangles inferred from
  the simulator texture. The mesh-projection check places both complete robot
  meshes inside provisional start rectangles. These rectangles are inferred from
  the repository texture and existing test, not independently surveyed official
  field geometry; this is a geometric result, not an official score. A preceding
  ideal run completed 100 simulated seconds; the corrected run was inspected
  after both robots stopped but not observed to 100 s.
- The first ideal run's stones missed the inferred central-wall rectangles by
  approximately 10 mm. The target was corrected from 0.75 to 0.90 m in the
  strategy and the corrected run was evaluated separately; the earlier logs are
  retained to expose the failure.
- Nominal configuration, seed 0: first launch had a blue connection failure.
  On retry, blue completed its sequence; yellow stopped on approach timeout at
  26.92 s without a stone. The retry uses the earlier placement waypoint; it is
  not a successful placement validation. See `perception-dual-nominal-retry`.
- Stress configuration, seed 0: yellow stopped on approach timeout at 28.51 s;
  blue completed its sequence using the earlier waypoint. See
  `perception-dual-stress`. Blue's drivetrain, encoders, IMU and LiDAR are
  currently ideal/simplified even when a stress profile is selected. Therefore
  the blue outcome is **not** evidence of nominal or stress robustness. The
  camera effect profile is not deliberately degraded in these runs; there is no
  independent moving opponent in dual-controller mode.

The 10 Hz cameras are a deliberate reduction from default configurations to
reduce queue loss. These are single runs, not a seed sweep. Logs include state
transitions and sampled detections, not full sensor traces. `--record` can
produce a replayable session without a lossless barrier; the session remains
marked incomplete and may contain gaps. Do not equate replay with a new
closed-loop trial. A synchronized truth trajectory, collision count, pose and
marker errors, processing-latency distribution, overlays and exported video are
not yet available. The graphical Godot arena shows the physical motion, but the
requested combined estimated-vs-actual debug panel is not implemented.

## Zones and rules

The [official Eurobot 2027 French rules](https://www.eurobot.org/wp-content/uploads/2026/10/Eurobot2027_Rules_FR.pdf)
state that the stone's vertical projection must overlap a construction zone,
and describe walls of 200 by 400 mm. The arrival evaluation here uses the
repository's provisional [-1.5,-1.0] by [-0.25,0.25] m rectangle and its mirror.
The approximate wall rectangles are X [-0.75,-0.55] m and [0.55,0.75] m, Z
[-0.2,0.2] m, inferred from the simulator texture. Obtain dimensioned official
plans and validate the model before claiming competition compliance.

Reproduce the geometry inspection with `python3 validation/evaluate_dual_snapshot.py
validation/results/perception-dual-corrected-ideal/evaluation.json` and the mesh
projection check with `godot --headless --path . --script
res://validation/check_dual_arrival.gd -- --sensor-foundations --dual-robot
--clean`. Set free command and stream ports as needed. The Python check uses a
conservative axis-aligned footprint; containment proves containment within its
provisional rectangle, while an overlap alone is not conclusive for a rotated
stone. The Godot check reconstructs the recorded pose, not the history.

## Tests and priorities

Python suite: 52 tests, 13 skipped for integration prerequisites. Godot suite:
37 scripts passed. Independent association, stopping and motion tests are in
`tests/python/test_perception_match.py`; broader system and replay coverage is
still needed.

Priorities for SENSOR-LAB-001: (1) implement equivalent blue dynamics, sensor
profiles, timing and independent camera calibration; (2) improve close-range
visibility, explicit ambiguity and gripper force/position feedback; (3) make
recording loss-accounted for both controllers and add timestamped evaluation,
collision and latency metrics with graphical overlays; (4) validate official
field geometry and hardware calibration; (5) exercise multiple seeds, sensor
loss, moving opponents and degraded optics. LiDAR blind areas and the assumption
of a stationary stack during short visual occlusions remain important limits.

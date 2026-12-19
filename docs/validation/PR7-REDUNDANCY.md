# PR #7 (`perception-driven-match-001`): redundancy audit

**Conclusion: every contribution of #7 is already on `main` (through #8, #9) or superseded by a more complete
version on this branch. #7 can be closed.** The audit is mechanical and reproducible; it did not rely on titles.

Method. #7 is one commit (`26b4c78`, merge base `0284063`) touching 36 files. For each file, compare #7's
content with this branch (`git diff HEAD origin/perception-driven-match-001 -- FILE`), then check by symbol
whether the behaviour that differs exists here.

| Group | Files | Result |
|---|---|---|
| `perception_match/` (controller, strategy, localization, LiDAR, tracking, control, camera, run, `__init__`, 3 configs) | 11 | **byte-identical** to this branch (already merged with #8) |
| `tests/python/test_perception_match.py`, `validation/check_dual_arrival.gd`, `validation/evaluate_dual_snapshot.py` | 3 | **byte-identical**; the 13 tests pass here |
| `validation/results/**` (trial logs, evaluations) | 17 | **byte-identical** |
| `docs/perception-driven-match-validation.md` | 1 | one sentence: this branch's version adds a pointer to the dual-robot status page |
| `perception_match/README.md` | 1 | #7 describes the second robot as having ideal sensors and an optional `--start-match`; #8 made blue's effects real and the start mandatory (both programs must signal ready). This branch's text is the later one |
| `tests/dual_robot_controls.gd`, `tests/run_godot_regressions.py` | 2 | #7 has no line that this branch lacks in the controls test (this branch adds a match-termination assertion); the regression runner here has the same helpers (`LEGACY_PHYSICS`, `GRAPHICAL`, `FIXTURES`, port helper) extended for the new tests |
| `match_bridge.gd` | 1 | #7's 8 distinct lines are the earlier forms of `start(scene, port, second)`, the second-robot action allow-list, the evaluation flag and the calibration/config responses; all exist here in the evolved form (131 further lines are #8/#10 additions) |
| `arena.gd` | 1 | #7's 120 distinct lines are earlier implementations of: the second robot's camera stream, `sensor_calibrations`, wheel-surface traction, ideal blue LiDAR/encoder/IMU, and a duplicated payload-clearance/collision routine for the second robot. Present here: `sensor_calibrations`, `update_wheel_surfaces`, `acquire_other_lidar` (with blind sectors and degradation), `drive_other_robot`, and one shared `move_robot_body(body, gripper, drivetrain, ...)` that applies payload clearance to both robots. Nothing in #7 is missing |

Not in #7 and not lost: nothing was found only in #7. The unresolved merge conflict (`arena.gd`,
`match_bridge.gd`, `perception_match/`, tests) exists precisely because #8 already contains these files.

Recommendation: close #7 with a comment pointing to #8 and #9 (merged) and #10. I did not close it myself: it
belongs to its author and closing is visible to the team.

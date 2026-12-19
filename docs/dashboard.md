# Match dashboard

Enable with the Godot user argument `--dashboard` (graphical sensor mode only; it is never built in
`--headless`, so headless matches are unaffected). `--dashboard-capture=DIR` saves PNGs of the window
(at t = 0, 5, 20, 40, 60, 90 simulated seconds). Through the autonomous runner:
`--godot-arg=--dashboard --godot-arg=--dashboard-capture=DIR`.

Keys: **F1** hides/shows the whole dashboard, **F2** field-only mode (panels, bar and central camera
hidden), **Esc** closes a zoomed camera. Click a camera thumbnail to enlarge it. Each section can be folded.
At 1280 × 720 the two panels (LiDAR, motors, IMU/odometry and the camera thumbnails per team) are visible at
once with no scrolling. With `central_camera_owner: "per_team"` each panel holds three cameras (on-board, lateral,
central, 88 × 50 px thumbnails) under a "CAMÉRAS · 3 · ÉQUIPE …" header and there is no shared central panel;
the other modes keep two thumbnails per team plus the central panel (see
[dual-team-sensor-symmetry.md](dual-team-sensor-symmetry.md) for the space trade-off). Below
1000 px width the panels shrink and scroll vertically.

`--dashboard-capture-every=S` saves a PNG every S simulated seconds (used for the time-lapse video).
`--dashboard-selftest=DIR` runs the automated checks described under "Self-test" below.

## Where the data comes from

| Widget | Source | Notes |
|---|---|---|
| LiDAR | delivered scans (`Arena.observe` tap) | same samples (latency, dropouts, degradation) as the match program; invalid points are drawn as red rim ticks; mount yaw from the LiDAR config is applied |
| Motors | consigne: `drivetrain.requested`; measure: encoder samples | measured rad/s from ticks over a ≥ 0.1 s window; Δ = measured − command; `SAT` when command reaches the 1.0 normalized limit or the profile `max_wheel_rad_s`. No torque or current is shown (not simulated) |
| IMU / odometry | delivered IMU and encoder samples | “MESURE BRUTE” vs “ESTIMATION” (Mecanum forward kinematics of measured wheel speeds) vs “DIAG SIMULATEUR” (privileged: drivetrain model velocity vs encoder estimate; never given to programs) |
| Cameras | `CameraStream.frame_tap` (captured) and `CameraStream.delivery_tap` (delivered) | The thumbnail is the GPU texture of the capture viewport, no CPU image copy: it shows the **last frame rendered by the simulator**, not necessarily the last one the program received. Each camera therefore shows two lines: `capturée <Hz> #<seq>` (rendered) and `livrée <Hz> #<seq> · perdues <n>` (completely written to the program's camera socket). Orange text means delivery is behind the capture (`en retard de n`) or has stopped (`NON LIVRÉE depuis x s`); `PÉRIMÉE` means nothing was captured recently; `INVALIDE` marks `valid=false` frames. In the legacy `both` mode the shared central camera is rendered once and its delivery is reported separately for each team; in `per_team` mode the central camera is an ordinary camera of each team, with its own counters. "Delivered" ends at the program's socket: frames the program's own SDK queue later discards (`robot.source.dropped_packets`) are not counted as lost here. Hawkeye 16 MP (4624×3472) targets are unchanged by thumbnail size |
| Clock | `simulation_time` | countdown from 100 s of simulated time; “×r” = simulated/real speed |
| Score | `Arena.match_score`, filled by the supervisor after a two-robot match | during the match: “—” and “SCORE NON ÉVALUÉ”. At the end the supervisor scores the final table state (see *End-of-match screen*) and the bar shows “SCORE PARTIEL” |

The UI refreshes at 10 Hz independently of sensor rates.

## End-of-match screen

With `"dashboard": true` in a two-robot match the supervisor, once the match has ended (`duration_elapsed`), asks the
simulator for the final table state (a supervisor-only request, protected by the supervisor nonce, never offered on a
controller endpoint and independent of `--evaluation`), scores it with `autonomy.scoring` (stones in construction
zones, walls, throne-room arrival), sends the result back and prints one JSON line
`{"event": "score", "yellow": n, "blue": n, "partial": true, "detail": {...}}`. The dashboard then shows a
"MATCH TERMINÉ" screen with both scores and their breakdown.

* The score is **partial and informative**: graal, PAMI, bombardment and vertical constructions (towers, door) are not
  modelled and count 0. It is not an official score and a scoring failure never turns a finished match into an error
  (a warning is printed and the bar keeps “SCORE NON ÉVALUÉ”).
* `"final_score": false` disables it; `"hold_after_match": true` (needs the dashboard) keeps the window open instead of
  closing it as soon as the match ends: **Enter** quits, **Esc** or a click hides the screen, **F3** shows it again,
  closing the window also quits. Without it the supervisor stops the simulator right after printing the score.
* The screen is saved as `dashboard_result_<n>.png` when `dashboard_capture` is set
  (`docs/validation/dual-team/end-screen-score.png`).

## Scoring audit

The simulator contains no authoritative scoring system (the end-of-match score above is computed by the supervisor from the final state). The evaluation tooling in `validation/` infers
zone occupancy offline from a snapshot and is explicitly provisional. Events a scorer would need and that
are not produced today: stone placement per construction zone/level (with who placed it), tower and wall
completion, throne-room occupancy at end of match, penalties and contacts. No competition rules have been
invented; once a scorer fills `Arena.match_score` (`{"yellow": n, "blue": n, "partial": bool}`) the bar shows it.

## Self-test

`godot ... -- --sensor-foundations --dual-robot --dashboard --dashboard-selftest=DIR` (with two programs
connected, e.g. through `match_supervisor.py` and `"godot_args": ["--dashboard-selftest=DIR"]`) drives the
real dashboard during a live match and writes `DIR/selftest.json` and screenshots. It sends synthetic key
events through the same input path as the keyboard (F1, F2, Esc), toggles a section header button, opens the
zoom by calling the function a thumbnail click calls (no synthetic mouse click), and
**really freezes** the yellow robot's IMU, encoders, LiDAR and cameras for 6 simulated seconds while the blue
robot stays live as a control. Each widget exposes a `state` (`ok`, `stale`, `unavailable`, `lagging`,
`undelivered`) that the test reads. With `--dashboard-selftest-stall` it instead checks captured-versus-delivered
reporting against a program that is really hung (`validation/stalled_consumer.py`, SIGSTOP). Results are in
`docs/validation/REPORT.md` (legacy profile) and `docs/validation/DUAL-TEAM-SYMMETRY-REPORT.md` (`per_team` profile: 21/21 and 7/7; the test expects six thumbnails there).

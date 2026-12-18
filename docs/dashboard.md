# Match dashboard

Enable with the Godot user argument `--dashboard` (graphical sensor mode only; it is never built in
`--headless`, so headless matches are unaffected). `--dashboard-capture=DIR` saves PNGs of the window
(at t = 0, 5, 20, 40, 60, 90 simulated seconds). Through the autonomous runner:
`--godot-arg=--dashboard --godot-arg=--dashboard-capture=DIR`.

Keys: **F1** hides/shows the whole dashboard, **F2** field-only mode, **Esc** closes a zoomed camera.
Click a camera thumbnail to enlarge it. Each section can be folded. Panels shrink below 1000 px width
and scroll vertically.

## Where the data comes from

| Widget | Source | Notes |
|---|---|---|
| LiDAR | delivered scans (`Arena.observe` tap) | same samples (latency, dropouts, degradation) as the match program; invalid points are drawn as red rim ticks; mount yaw from the LiDAR config is applied |
| Motors | consigne: `drivetrain.requested`; measure: encoder samples | measured rad/s from ticks over a ≥ 0.1 s window; Δ = measured − command; `SAT` when command reaches the 1.0 normalized limit or the profile `max_wheel_rad_s`. No torque or current is shown (not simulated) |
| IMU / odometry | delivered IMU and encoder samples | “MESURE BRUTE” vs “ESTIMATION” (Mecanum forward kinematics of measured wheel speeds) vs “DIAG SIMULATEUR” (privileged: drivetrain model velocity vs encoder estimate; never given to programs) |
| Cameras | `CameraStream.frame_tap` | GPU texture of the capture viewport, no CPU image copy; resolution = capture viewport size, rate and age from capture timestamps. Hawkeye 16 MP (4624×3472) targets are unchanged by thumbnail size |
| Clock | `simulation_time` | countdown from 100 s of simulated time; “×r” = simulated/real speed |
| Score | `Arena.match_score` | **not implemented**: shows “—” and “SCORE NON ÉVALUÉ” |

The UI refreshes at 10 Hz independently of sensor rates.

## Scoring audit

The simulator contains no authoritative scoring system. The evaluation tooling in `validation/` infers
zone occupancy offline from a snapshot and is explicitly provisional. Events a scorer would need and that
are not produced today: stone placement per construction zone/level (with who placed it), tower and wall
completion, throne-room occupancy at end of match, penalties and contacts. No competition rules have been
invented; once a scorer fills `Arena.match_score` (`{"yellow": n, "blue": n, "partial": bool}`) the bar shows it.

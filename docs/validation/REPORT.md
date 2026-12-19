# MATCH-SDK-READINESS-001: validation and benchmark report

Branch `match-sdk-readiness-001`, Godot 4.7, Python 3.14, macOS (12 cores). Raw data: `data/`; reproduce with
`python3 -m validation.run_all OUT_DIR [scenario…]` then `python3 -m validation.analyze OUT_DIR`
(`validation/` contains the harness: a public-SDK benchmark program, a scenario runner sampling CPU and memory of
the simulator and program processes, and a Godot-side FPS/memory log enabled by `--perf-log=FILE`).

**Honest caveat on timing.** Another project was running about 4 cores of headless Godot (load average 6–8 on
12 cores) during every measurement, and I did not stop it. Simulation-vs-real-time ratios, sensor rates and
loss are robust to that; FPS, CPU and latency figures are indicative and were noisy between series (the same
nominal scenario gave 122 FPS in one series and 59 FPS in another). Each scenario is one 100 s match, one run:
no variance estimate.

## Results

| # | Check | Result |
|---|---|---|
| 1 | Clean checkout: clone the branch, venv, `pip install -r requirements.txt numpy`, Godot import, Python tests, starter through the supervisor | **Pass.** 118 Python tests OK (35 skipped, they need a live simulator); starter 11/11 checks for both teams. Done by cloning the local branch (not the remote), following the guide's commands |
| 2 | Godot regression suite (full) | **Pass**, 53 passed, 0 failed |
| 3 | Full 100 s match, two independent programs (benchmark program, all sensors, driving) | **Pass.** Both reach `ended`, `duration_elapsed`, at sim time 100.0 s; sim/real = 1.00 |
| 4 | Chrono | status clock reaches exactly 100.0 s; commands after the end raise `match inactif`; dashboard clock follows simulated time (shows `×0.97–1.01` real-time ratio) |
| 5 | Motors stop at the end | **Pass** (recording scenario, both teams): encoder delta over 0.4 s after the end `[0,0,0,0]`, `drive` after the end refused |
| 6 | Disconnect of one program (blue leaves at sim 30 s) | **Pass.** Yellow keeps running to the end of the match with unchanged rates and no loss; the dashboard marks blue "programme déconnecté", its motors at zero (`screenshots/dashboard-blue-disconnected-60s.png`). The blue robot stops (watchdog/close). Reconnection not tested |
| 7 | No ground-truth leak | **Pass (static + runtime).** `tests/python/test_match_sdk_public_surface.py`: programs import only the public SDK, never reach the raw connection or the strings `evaluation`/`camera_truth`; the `MatchRobot` public surface is a fixed set; the connection refuses a reply carrying `odometry`. The reference program passes the earlier audit. The dashboard LiDAR widget draws the delivered scan only |
| 8 | Symmetry | **Partial.** Same program, both teams, team frame: identical state sequences up to the grasp, final poses identical within 5 mm (0.001, 1.31–1.32 m, −90°). Outcomes differ: blue grasped, lifted, transported and released the stone; yellow's grasp failed after one retry (it returned without lifting). Not caused by SDK or geometry (rotation, not mirror: unit-tested), probably stone content/physics randomness; not identified. Starter checks are identical for both teams. With a **central camera**, blue's other cameras are starved (below) |
| 9 | Record / replay | **Pass for non-visual and camera data.** `dual-camera-lossless` 100 s: 138.6 MB SQLite, `sensor_match_session.py validate` valid, replay returns exactly 10 000 IMU, 10 000 encoder, 1 000 LiDAR and 1 000 per-camera samples per owner, plus the shared central camera. This is the pre-existing recording stack, not new code |
| 10 | Widgets: nominal / degraded / unavailable / disconnect | Nominal, `stress` profile (encoder dropouts 3.6 %, LiDAR latency), central camera unavailable (default), blue disconnected, compact 800×450 layout: all rendered (`screenshots/`). **Stale-frame freezing was not provoked** (no scenario freezes a sensor) |
| 11 | Dashboard on/off | below |
| 12 | Hawkeye 16 MP | **Not validated, experimental.** below |

### Regression

Full `python3 tests/run_godot_regressions.py`: **53 passed, 0 failed** (run after the last Godot change).

### Dashboard on / off (nominal, dual, graphical, cameras 640×360)

| | off | on |
|---|---|---|
| sim time / real time | 1.00 | 1.00 |
| Godot FPS (mean / p5), series A | 122 / 120 | 116 / 104 |
| Godot FPS (mean / p5), series B (loaded machine) | 59.5 / 59 | 50.2 / 44 |
| Godot CPU, series B (mean, one core = 100 %) | 86 % | 91 % |
| Godot RSS max, series B | 275 MB | 319 MB |
| program CPU / RSS | 3 % / 45 MB | 3 % / 46 MB |
| sensor rates (yellow) | enc 100.2, IMU 100.3, cameras 30.1, LiDAR 10.0 Hz | identical |
| sequence gaps | 0 (IMU, cameras, LiDAR) | 0–2 camera frames |
| delivery latency to the program (acquisition → received, mean / max) | IMU+enc 42 / 90 ms, LiDAR 41 / 71 ms, camera 18 / 58 ms | 45 / 124, 47 / 88, 22 / 110 ms |

The dashboard costs about 5–16 % FPS, one more CPU-point and about 44 MB, and does not change sensor rates or
simulation speed. Latencies are one-way on the same machine measured with `MatchRobot.clock_offset()` (error bound
in the data files); on a loaded machine they are indicative only. Encoder streams show a one-time gap of 10–11
samples at connection, none afterwards.

### Central camera (shared) and Hawkeye 16 MP

| Scenario (100 s, dashboard off) | sim/real | Godot FPS | yellow cameras | blue cameras |
|---|---|---|---|---|
| nominal, no central | 1.00 | 59 | 30 Hz | 30 Hz |
| nominal + shared central 640×360 | 1.00 | 30 | 29.9 Hz | **15.0 Hz** (1 510 frames lost) |
| Hawkeye reference central (4624×3472 @10 Hz) + nominal laterals | **0.56** | 9 | central 5.5 Hz, others 15.5 Hz | central 7.8 Hz, others 7.8 Hz |

Video memory peaked at 163 MB with Hawkeye (38 MB nominal). IMU, encoders and LiDAR stayed at 100 / 100 / 10 Hz
in every case (no loss). So: **a 16 MP central camera does not run in real time on this machine and shares the
rendering budget unequally between the teams**; the shared 640×360 central camera also starves blue's cameras
(blue is not given an equal share). A long (>100 s) Hawkeye run was not attempted, since a single 100 s match
already fails real time. Lossless recording (`dual-camera-lossless`) holds all cameras at 10 Hz, simulation runs at
0.46× real time and Godot reaches 3.3 GB RSS; the recording is 139 MB for 100 s.

## Reference autonomous program

Same code for both teams (`--team`), independent processes, public SDK only. Dual graphical match: both teams went
INIT → DEPARTURE → TARGET_SELECTION → APPROACH → ALIGNMENT → GRASP …; blue completed the stone cycle (release at
28.9 s, safe stop at 32 s), yellow failed its grasp and safe-stopped at 40 s. Single-robot Stage-A seed 0 through the SDK: success
in 2 of 3 runs, one early grasp failure (cause not identified). It is a baseline, not a competition strategy.

## Scoring

The simulator has no scoring system; the dashboard shows "SCORE NON ÉVALUÉ" and flags which events are missing
([../dashboard.md](../dashboard.md)). No scoring scenario could be validated.

## Remaining limitations and open points

1. No authoritative score; no rules engine.
2. Hawkeye 16 MP is experimental: not real time, unequal between teams. Shared central camera starves blue's cameras.
3. Symmetry of outcome not achieved in one reference run (yellow grasp failure), cause unknown; flaky grasp seen in single-robot runs.
4. Motor feedback (setpoint, measured wheel speed, saturation) is shown by the dashboard from simulator data but is not exposed through the SDK; the dashboard marks it as a privileged simulator diagnostic.
5. Dashboard: side panels scroll and clip the camera thumbnails at 1280×720; field-only (F2) and fullscreen modes and widget folding were built but not captured in screenshots; stale-frame state not provoked; dashboard overlays the 3D view instead of re-centring it.
6. Same-user processes are not isolated (tokens are capabilities, not a sandbox); in dual mode there is no evaluation channel.
7. PR #7 (`perception-driven-match-001`) was not merged: it conflicts with #8, which already embeds a variant of it. Needs the owners' decision.
8. Timing figures come from a loaded machine, single runs; repeat on a quiet machine before quoting FPS or CPU.
9. Not done: video with narration (a 10× time-lapse of a 100 s reference match is provided: `match_dashboard_timelapse_10x.mp4`), hardware backend, reconnection test.

## Artefacts

`screenshots/` (nominal, central camera, stress profile, blue disconnected, Hawkeye, reference match at 30 s, compact
layout) · `match_dashboard_timelapse_10x.mp4` (frames every simulated second, 10 fps) · `data/` (per-scenario program
reports, `summary-perf.json`, `summary-functional.json`, machine load) · [developer guide](../MATCH-DEVELOPER-GUIDE.md) ·
[SDK reference](../MATCH-SDK-REFERENCE.md).

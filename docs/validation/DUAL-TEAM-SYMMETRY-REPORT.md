# DUAL-TEAM-SENSOR-SYMMETRY-001 — validation report

Host: Apple M3 Pro, macOS, Godot 4.7.1 (graphical, Metal), Python 3.14, all processes on one machine.
Reference: [dual-team-sensor-symmetry.md](../dual-team-sensor-symmetry.md). Raw data: [dual-team/](dual-team/)
(`summary.json`, per-scenario `raw/*/{yellow,blue}.json`, `recording-check.json`, `calibrations.json`).

## 1. Starting state (main at 363d159)

* `central_blue` (commit 541de82) existed as a fourth camera for single-robot runs; in dual mode `arena.gd` erased it
  from the acquisitions, and the central camera could only be hidden, given to one team or **shared** (`both`).
* SDK documentation, dashboard and guides described a shared central camera and five cameras.
* The lateral pair is a 180° rotation (tested), the `central_blue` mount a mirror image on x = 0.

## 2. What changed

* New `simulation.central_camera_owner: "per_team"`: yellow `central` ← mast camera, blue `central` ← the
  `central_blue` mast camera, each on its own stream, token, scheduler, session and calibration (`sim_central_blue_…`).
  Other values and single-robot behaviour are untouched; `central_blue` is now explicit in `sensor_config.json`.
* Dashboard: the six cameras are grouped by team; central panel only in legacy modes.
* Bridges (calibrations, observation info, lossless expected counts) and the recorder inputs know the per-team central.
* Demo profile `examples/match_starter/supervisor-symmetric.json` + `examples/configs/dual-team-{symmetry,reduced,hawkeye-16mp}.json`.
* Tests: `tests/dual_team_cameras.gd` (geometry/inventory), `tests/python/test_dual_team_isolation.py` (graphical:
  cross-token refusals, no ground truth, real data, independent disconnect), `validation/dual_team_symmetry.py`
  (scenario runner, per-team statistics, recording check), `bench_program --probe`.

## 3. Geometry (checked on the delivered calibrations)

| Camera | Frame | Position (standard frame, m) | Optical axis |
|---|---|---|---|
| yellow central | world | (1.12, **+0.11**, 1.44) | (−0.639, **−0.059**, −0.767) |
| blue central | world | (1.12, −0.11, 1.44) | (−0.639, 0.059, −0.767) |
| yellow lateral | world | (**0.93, 1.594**, 0.96) | (**−0.482, −0.779**, −0.402) |
| blue lateral | world | (−0.93, −1.594, 0.96) | (0.482, 0.779, −0.402) |
| yellow / blue robot | robot_base | (0.103, 0, 0.226) | (0.990, 0, −0.141) both |

World +Y is the yellow side: **each team's mast cameras are on its own colour** (see `docs/dual-team-sensor-symmetry.md` §2 for the rule sources). Central pair: reflection about the plane x_Godot = 0 (one mast). Lateral pair: rotation by 180° about the vertical.
`tests/dual_team_cameras.gd` asserts the right relation **and that the other one does not hold** for each pair,
unit determinant (no mirrored image), equal intrinsics and sizes. **Assumptions to confirm by a human:** that
the platform half of each colour is on that team's side, and the exact support positions along the end edges (the
lateral mast now sits on the corner support at x = ±0.93 m, as read off the rules' plan); the values remain provisional.
*Correction, same PR:* `dual-team/calibrations.json` was updated by swapping the two teams' position and axis for these two cameras (intrinsics are equal); the live geometry is asserted by `tests/dual_team_cameras.gd`, the 100 s scenario numbers were not re-measured (a trial with the reference program for both teams still completed, 11 to 11). The first revision had the two teams' cameras on the opponent's side; fixed after checking the rules.

## 4. Isolation (real data, not only metadata)

`test_dual_team_isolation.py` (graphical Godot, tokens on) — passes:

* yellow token refused on blue command and camera ports and vice versa (authentication error, connection closed, no
  data); no token → no data;
* `evaluation`, `camera_truth`, `recording_mode`, `recording_barrier`, `odometry`, `opponent`, `stones`, `pose` refused
  for both teams; `status`/configuration/frame metadata contain none of the ground-truth keys;
* ≥ 90 frame groups on each team: exactly `{central, lateral, robot}`, `owner_id`, match session, wire session and
  calibration ID are the team's own on every frame, sizes equal the calibration, valid JPEG, strictly increasing
  sequences, non-decreasing timestamps, images change; LiDAR/IMU/encoder samples carry the team's owner/session;
  the two central cameras have different calibrations **and different pixels**;
* yellow disconnecting (camera + command): blue's clock keeps advancing, its cameras keep delivering, the match is
  not ended. Match-length confirmation: scenario `disconnect` (yellow leaves at 30 s, blue completes 99.7 s).

The 100 s `bench_program --probe` runs additionally check, from what each program received: identity fields, delivered
calibration vs frame calibration ID, distinct images, LiDAR/IMU/encoder values (`isolation_problems: []` in every
scenario). Scope: see the reference §3 (not a sandbox against malicious same-user processes).

## 5. 100 s matches, per team (same program, `MATRIX_TEAM` differs)

Rates are effective, in simulated time; "gaps" are sequence gaps seen by the program (frames lost before
delivery); latency is wall-clock acquisition → reception (minimum-RTT clock offset, uncertainty ≈ ms).

| Scenario | Camera Hz Y / B | Camera loss Y / B | Camera latency mean (max) ms Y / B | LiDAR Hz | IMU Hz | Encoders Hz |
|---|---|---|---|---|---|---|
| nominal, no dashboard (640×360, 30 Hz) | 30.04 / 30.04 | 0.13 % / 0.13 % (4 groups, start-up) | 27.8 (92) / 18.3 (82) | 10.03 / 10.02 | 100.2 / 100.2 | 100.1 / 100.1 |
| nominal + dashboard | 27.43 / 27.43 | 8.97 % / 8.97 % | 36.8 (135) / 27.3 (127) | 10.04 / 10.03 | 100.4 / 100.4 | 100.3 / 100.3 |
| reduced (320×180, 30 Hz) | 30.05 / 30.05 | 0 / 0 | 18.8 (44) / 12.1 (37) | 10.01 / 10.01 | 100.2 / 100.2 | 100.0 / 100.1 |
| Hawkeye 16 MP, six cameras, 10 Hz | **0.58 / 0.41** | **94.0 % / 95.8 %** | 923 (1138) / 580 (878) | 10.0 / 9.99 | 100.1 / 100.1 | 100.0 / 100.0 |
| recording, lossless, 320×240, 10 Hz | 10.01 / 10.01 | 0 / 0 | 19.4 / 12.6 | 10.01 / 10.01 | 100.1 / 100.1 | 100.1 / 100.1 |

Each program received its three cameras, LiDAR, IMU and encoders in every scenario (`calibrations.json`, `raw/`).
Godot mean CPU / peak RSS: nominal 87 % / 285 MB, with dashboard 96 % / 325 MB, reduced 72 % / 272 MB,
16 MP 118 % / 761 MB (and 768 MB video memory).

**Symmetry and residual differences**

* Rates, delivered counts and loss are identical between teams for every sensor in the real-time scenarios (the three
  cameras of a team are dropped together, and the same acquisitions are dropped for both teams).
* **Residual 1 — delivery latency:** the yellow camera stream is consistently ≈ 6–10 ms (≈ 30–50 %) slower than the
  blue one (e.g. 27.8 vs 18.3 ms); non-camera sensors are equal within ≈ 1 ms. The two streams are served by the same
  process in a fixed order (yellow first) and the configured latencies are identical, so this is a simulator
  scheduling artefact, not a configured difference. It was not removed.
* **Residual 2 — start-up:** 10–11 encoder and 4–14 camera samples are lost on connection, equally for both teams.
* **Residual 3 — 16 MP:** not real time (≈ 0.17× simulated speed on this host); only ≈ 5 % of the 10 Hz frames reach a
  program and yellow gets ≈ 40 % more than blue (58 vs 41 groups). This is the load-dependent, unfair regime; the
  non-camera sensors are unaffected. Limits are measured, as requested; real-time 16 MP is out of scope.
* Dashboard load costs frames at 640×360 (9 % in that run vs 0.13 % without it): run the dashboard for demonstrations,
  not for measurements. A first dashboard run (not kept) lost 38 % of frames after the window was enlarged to
  3600×2025 during the match, which shows how sensitive delivery is to display load.
* Capture (`capturée`) and delivery (`livrée`) are shown separately in the dashboard; its "perdues" counter (captured −
  delivered, 176 at 60 s in the screenshot) includes frames dropped before delivery, consistent with the 9 % above.

## 6. Recording and replay of the six streams

Lossless supervisor recording (`recording`, 100 s, 320×240, 10 Hz, six cameras): `sensor_match_session`/
`validate_match_recording` reports no error, and the replay source (checksums and identity verified per sample)
yields 1000 frames per camera and per owner (yellow/blue × central/lateral/robot), 10 000 IMU and encoder samples and
1000 LiDAR scans per owner. Each camera is stored under its owner with that owner's calibration
(`sim_central_320x240_v1` / `sim_central_blue_320x240_v1`, `sim_lateral_…`, `sim_robot_…`); no `shared` stream is
produced. See `dual-team/recording-check.json`.

## 7. Dashboard at 1280 × 720

![dashboard](dual-team/dashboard-1280x720.png) — `dual-team/dashboard-1280x720.png` (t = 60 s, captured at exactly
1280×720). All six cameras (three per team panel), two LiDARs, IMUs, encoder/motor bars and gripper states are visible
without scrolling. **Compromise for human validation:** thumbnails shrink from 96×54 to 88×50 and LiDAR/IMU
widgets are 14/6 px shorter; text is 8–9 px. Click a thumbnail to enlarge. Short video (10× time-lapse of 100 captures):
`dual-team/dashboard-demo-10x.mp4`; the six received images at t = 50 s: `dual-team/six-cameras-t50s.jpg`.

## 8. Regressions and commands (this branch)

From a **clean clone** of the branch (new venv, `godot --headless --path . --import`), commit 54fe47b:

```sh
python3 tests/run_godot_regressions.py                                   # 55 passed; 0 failed (incl. dual_team_cameras)
RUN_CAMERA_GRAPHICAL=1 PYTHONPATH=.:tests/python python3 -m unittest tests.python.test_dual_team_isolation   # OK (8.5 s)
python3 -m unittest discover -s tests/python                             # 126 tests OK, 37 skipped (opt-in integration tests)
python3 match_supervisor.py examples/match_starter/supervisor-symmetric.json   # the demo
```

Demo: the same `examples.match_starter.main` run for yellow and blue, both `12 passed, 0 failed` including
`sensor central` (30 Hz, 640×360) next to `robot` and `lateral`; the match ran to `duration_elapsed` at 100 s
(`dual-team/clean-checkout-demo.log`). Measurement scenarios (section 5) were run from the working tree of the same
code with `python3 -m validation.dual_team_symmetry run OUT [scenario…]` then `analyze OUT` and
`recording-check OUT`.

### 8.1 Optional tests, dashboard self-test, autonomous program (second pass, working tree)

| Item | Command / condition | Result |
|---|---|---|
| Opt-in Python integration, headless | `RUN_GODOT_INTEGRATION=1 python3 -m unittest discover -s tests/python` | 126 run, 17 skipped, **3 failures**, all three **also fail on a clean `origin/main`**: `test_dual_lifecycle_integration.test_barrier_disconnect_and_permissions`, `test_match_starter_integration.test_two_processes` (headless Godot renders no camera images, so the starter's `robot`/`lateral` checks fail), `test_match_supervisor_integration.test_two_starter_programs_use_assigned_ports`. Not caused by this change; not fixed here. |
| Opt-in graphical camera/auth/lossless/motion tests | `RUN_CAMERA_GRAPHICAL=1`, with `DUAL_CENTRAL_OWNER` = none / per_team / both, and `AUTH_GRAPHICAL=1` (with and without `AUTH_SHARED=1`) | 6 tests × 5 configurations, **all pass** |
| Recording and supervisor integration, six variants | `MATCH_CAPTURE_GRAPHICAL`, `MATCH_CAPTURE_SHARED`, `MATCH_CAPTURE_AUTH`, `LOSSLESS_NONVISUAL`, `LOSSLESS_CAMERAS` (+ `RUN_RECORDING_*`) | 19 tests each: all pass except `test_two_starter_programs_use_assigned_ports` (the same failure as on `main`) |
| Dashboard self-test, six-camera profile | supervisor + `--dashboard-selftest=DIR` | **21/21** (`dual-team/selftest/`): content 612 px in a 624 px panel (no scrolling at 1280×720), six thumbnails visible, a real freeze of every yellow sensor (including its central camera) flagged while blue stays ok, recovery, F1/F2/Esc/fold/zoom |
| Dashboard self-test, hung program | `--dashboard-selftest-stall` + `validation/stalled_consumer.py` | **7/7** (`dual-team/stall/`) |
| Autonomous reference program, both teams, six cameras | `examples.reference_match.main` for yellow and blue under `dual-team-symmetry.json`, `autonomy/configs/base.json`, then `dual_team_central_beacon.json` | Both runs: 100 s, each program received `central`, `lateral`, `robot`, ran its whole state machine to `SAFE_STOP`, stone grasp and release logged for both teams (yellow's first grasp failed, second succeeded in the default run). Score not evaluated. |

Findings from this pass:

* The self-test's expectation of "five cameras" was updated (six thumbnails in `per_team`). Its freeze of only
  `robot` and `lateral` (central kept running) exposed a **real bug, now fixed**: after re-enabling, those two
  cameras were captured again but never delivered (captured #571, delivered stuck at #420).
  *Cause:* `sensor_scheduler.gd` accumulated each sensor's phase only while it was enabled. After a pause of an odd
  number of ticks, `robot`/`lateral` (30 Hz on a 60 Hz tick) fell on the ticks opposite to `central`, so their
  frames and `central`'s were never in the same camera packet. The stream keeps one latest-packet slot sent once per
  render frame, and the central-only packet always overwrote the robot/lateral one before it was sent: a
  deterministic starvation, not load. It could only occur with a runtime disable/enable (a test hook), never in a
  normal match, where all cameras start in phase.
  *Fix:* the due tick is now computed from the global tick (`floor(t·f/rate)` increments), so a re-enabled sensor
  rejoins the shared grid; sensors enabled from the start produce exactly the same ticks and sequences as before.
  *Checks:* new `tests/sensor_scheduler_rejoin.gd` (fails on the old code, passes now); the original partial freeze
  in the dashboard self-test now passes 21/21 with `robot`/`lateral` back to "livrée 30 Hz" 5 s after the resume;
  Godot regressions 56/56.
* The reference program does not exploit the central camera: with `controller.beacon_cameras = ["central"]` it
  logged no beacon fix on either team. Offline, ArUco finds stone markers and, in yellow's view, the *blue* plate
  (ID 1), but never the team's own plate at 640×360 in the sampled frames, so there was nothing to fix on. Using the
  mast cameras for localisation would need work in the program; it was not attempted.

**Could not be run:** `test_autonomy_replay` (needs `AUTONOMY_REPLAY_SESSION`, a session recorded by `autonomy.run`
with ground truth, which this pass did not produce) and the benchmark-output variants (`CAMERA_BENCHMARK_OUTPUT`,
`CAMERA_RESOLUTION`, `LOSSLESS_LATENCY`, `DUAL_CAMERA_HAWKEYE`), which are long benchmarks rather than pass/fail tests.
The six-camera 16 MP case is covered by the measured `hawkeye16` scenario instead.

## 9. Limitations

* Single host, single run per scenario; no confidence intervals. Latency/CPU numbers are samples.
* Geometry values are the repository's provisional ones; reflection (central) vs rotation (lateral) must be confirmed
  against the real field.
* Isolation is protection against planned cross-access, not a process sandbox.
* The yellow command port can serve the evaluation channel if Godot is started with `--evaluation` (not in the demo
  profile); this pre-existing development hook is the one asymmetry left and is documented.
* Calibration IDs of `lateral`/`robot` are equal for both teams (unchanged); `central` differs.
* 16 MP six-camera streaming is not real time and unfair between teams under overload.

## 8.2 Optional beacon-support cameras

`support_a` / `support_b` (see `docs/dual-team-sensor-symmetry.md`) are off by default. With both enabled (`dual-team-all-sites.json`): 100 s bench trial, five camera/stream rows per team on the dashboard, all programs received every camera; lossless recording (`python3 -m validation.dual_team_symmetry run OUT recording_sites`, then `recording-check OUT recording_sites`): 0 errors, 1000 frames of each support per team, owners and calibration ids verified. Godot regressions 57/57, Python 130 OK. Masts now sit directly under their camera box; the former lateral mast at x = ±0.72 (a duplicate of the corner support) was moved to x = ±0.93.

# MATCH-SDK-READINESS-001: validation and benchmark report

Branch `match-sdk-readiness-001` (PR #10), Godot 4.7, Python 3.14, macOS, 12 cores. Raw data in `data/`.
Reproduce with `python3 -m validation.run_all OUT_DIR [scenario…]`, `python3 -m validation.analyze OUT_DIR`
and `python3 -m validation.check_symmetry OUT_DIR/SCENARIO`; the dashboard checks run in the simulator with
`--dashboard-selftest` (see [../dashboard.md](../dashboard.md)).

Update after review (this revision): camera acquisition symmetry fixed, dashboard compacted, captured-versus-delivered
frames distinguished, stale states and F1/F2 verified by an automated test, NumPy added to `requirements.txt`,
PR #7 audited, regressions rerun.

**Measurement conditions.** The final series (`data/baseline_*`, `central_on`, `recording`, `disconnect`) ran with no
other Godot process on the machine (load average 2.6–4.2); `hawkeye_on` ran at load 7.7. One 100 s match per
scenario, no variance estimate. FPS and CPU are indicative; sim/real ratios, rates and losses are robust.

## Fixed in this revision

### 1. Camera acquisition symmetry with the shared central camera

*Cause* (`camera_stream.gd`): the second team's stream has two packet sources (its private frame and the shared
central frame) but sent **one packet per render frame**, so it was capped at about half the camera rate as soon as
rendering ran below twice the camera rate; the owner of the shared camera sent one combined packet and was not
capped. Separately, in the owner's private packet the central frame could be overwritten by the next capture when a
large frame (Hawkeye) was slow to send, while the other team received it through a dedicated slot.
*Fix*: both teams now receive the shared central frame through the same latest-frame slot (not in the renderer's
private packet), and a stream drains up to two packets per render frame.
*Check*: `validation/check_symmetry.py` compares both teams' rates and sequence gaps per sensor (tolerance 2 %); its
unit test is `tests/python/test_camera_symmetry_check.py`, and `run_all` runs it after every scenario.

| Scenario (100 s) | before: yellow / blue camera rate | after: yellow / blue |
|---|---|---|
| shared central 640×360 | 29.9 Hz / **15.0 Hz** (blue: 1 510 frames lost) | **30.06 / 30.06 Hz**, 1 / 1 frames lost (stream start) |
| Hawkeye reference central (4624×3472, 10 Hz) | central 5.5 / **7.8 Hz** (457 / 229 lost), lateral 15.5 / **7.8 Hz** | central **10.05 / 10.05 Hz** (0 lost), lateral **16.09 / 16.09 Hz** (1 399 / 1 399 lost) |
| lossless recording, 4 cameras + central | 10.01 / 10.01 Hz | 10.01 / 10.01 Hz, 0 lost |

`check_symmetry` returns ASYMMETRIC on the "before" data (`data/before-fix/`) and SYMMETRIC on every final scenario.
Symmetry of *rates and losses* is achieved. **A residual asymmetry remains in delivery latency**: yellow's camera
frames reach the program 7–9 ms later than blue's in nominal runs (21–25 ms vs 14–16 ms) and about 40 ms later with
Hawkeye (108 vs 67 ms), because yellow's capture and encoding run first in each physics step; central camera
latency is identical (30.5 / 30.6 ms). It was not removed.

### 2. Dashboard compacted: five cameras at 1280 × 720 without scrolling

The camera section is now two 96×54 thumbnails with text beside them (was 62 px high images below 178 px of
section), the LiDAR and motor widgets are shorter, and the central camera is the 5th thumbnail. In the live test
the panel content is **588 px for 624 px available** and **5 of 5 thumbnails are inside the window**
(`screenshots/dashboard-1280x720-five-cameras.png`). The layout below 1000 px width was **not** rechecked with the
new widget sizes (it still scrolls by design).

### 3. Captured versus delivered images

The thumbnail is the GPU texture of the capture viewport: it shows the last frame the **simulator rendered**. Each
camera now also reports the last frame **delivered**, counted when a packet has been completely written to the
program's camera socket (`CameraStream.delivery_tap`), with a loss count, and flags a delivery that lags or has stopped.
Verified against a program that is really hung (`validation/stalled_consumer.py`: `SIGSTOP` for 25 s, then
`SIGCONT`): the yellow panel read `capturée 30 Hz #837 / livrée 30 Hz #309 · perdues 530 / NON LIVRÉE depuis 17.6 s`,
the central camera read `jaune : livrée #308` against capture `#837` while blue stayed at `#837`, and after the resume
the state returned to ok (`screenshots/dashboard-program-hung-captured-vs-delivered.png`, `data/stall/selftest.json`, 7/7).
*Scope*: "delivered" ends at the socket of the program. Frames the program's own SDK queue discards later
(`robot.source.dropped_packets`) are not visible to the dashboard. A program that merely stops *reading* in a loop is
not detected either, because the SDK receiver thread keeps draining the socket (tried, documented in the dashboard page).

### 4. Stale states and F1 / F2 (automated, in a live dual match)

`dashboard_selftest.gd`: 21/21 checks pass (`data/selftest/selftest.json`, screenshots in `screenshots/`).
* **F2** (synthetic key through the input path): panels, top bar and central camera hidden; second F2 restores them.
* **F1**: whole dashboard hidden, and shown again.
* **Stale**: yellow's IMU, encoders, LiDAR and cameras are really stopped at t = 14 s for 6 simulated seconds while the
  simulation and the blue robot keep running. At t = 19 s yellow's four widgets read `stale` (LiDAR `âge 5.02 s PÉRIMÉ`,
  IMU `PÉRIMÉ`, motors greyed, cameras `PÉRIMÉE · NON LIVRÉE depuis 5.0 s`), the blue widgets stay `ok`; at t = 25 s
  yellow is `ok` again.
* Section folding hides its widget; the zoom opens (through the function a thumbnail click calls, **not a synthetic
  mouse click**) and Esc closes it; no panel needs scrolling; the five cameras are visible.

### 5. Dependencies

`requirements.txt` now lists `numpy>=1.24` next to OpenCV (the reference program and two test modules import it);
the guide's install line is `pip install -r requirements.txt`. The previous revision's clean-checkout run installed NumPy by hand;
the final one (result 2 below) uses the file alone and imports `numpy` 2.5 and OpenCV 4.14.

### 6. PR #7 redundancy

[PR7-REDUNDANCY.md](PR7-REDUNDANCY.md): 31 of its 36 files are byte-identical on this branch, the remaining 5 contain only
earlier versions of code that #8 rewrote, and every function or behaviour in them exists here in a more complete form.
**Recommendation: close #7** (superseded by #8, #9 and #10). I did not close it.

## Results (all scenarios, final code)

| # | Check | Result |
|---|---|---|
| 1 | Godot regression suite | **53 passed, 0 failed** (after all code changes) |
| 2 | Python tests, clean checkout (`pip install -r requirements.txt` only) | **124 passed** (35 skipped, they need a live simulator); starter 11/11 checks for both teams |
| 3 | Full 100 s match, two independent programs | pass: both reach `ended`/`duration_elapsed` at 100.0 s, sim/real 1.00 |
| 4 | Chrono, motors at the end | pass: after the end both teams' encoders do not move (`[0,0,0,0]`) and `drive` is refused (`match inactif`) |
| 5 | One program disconnects (blue at 30 s) | pass: yellow continues to the end with unchanged rates and no loss; dashboard marks blue disconnected |
| 6 | No ground-truth leak | pass: `tests/python/test_match_sdk_public_surface.py` |
| 7 | Record / replay (central + 4 cameras, 100 s, lossless) | pass: 138.7 MB, `validate` valid, replay returns the shared central camera 1 000 frames; both teams 10.01 Hz, 0 lost |
| 8 | Camera acquisition symmetry | pass in every scenario (see above) |
| 9 | Dashboard on/off | below |
| 10 | Hawkeye 16 MP | **not real time**, symmetric between teams (below); not a merge blocker |

### Dashboard on / off (nominal, dual, graphical, 640×360 cameras, quiet machine)

| | off | on |
|---|---|---|
| sim time / real time | 1.00 | 1.00 |
| Godot FPS (mean / p5) | 71.5 / 68 | 66.8 / 61 (−6.6 %) |
| Godot CPU (one core = 100 %) | 73 % | 79 % |
| Godot RSS max | 275 MB | 319 MB |
| program CPU / RSS | 1.8 % / 45 MB | 1.9 % / 45 MB |
| yellow rates: encoders, IMU, cameras, LiDAR | 100.1, 100.2, 30.1, 10.0 Hz | 100.1, 100.2, 30.1, 10.0 Hz |
| sequence gaps (cameras, IMU, LiDAR) | 0 | 0 |
| delivery latency camera / IMU+enc / LiDAR (mean) | 21 / 37 / 38 ms | 23 / 38 / 40 ms |

The encoders show a one-time gap of 10–11 samples when the stream connects, none afterwards.

### Shared central camera and Hawkeye

| Scenario | sim/real | Godot FPS | cameras yellow = blue |
|---|---|---|---|
| nominal, no central | 1.00 | 71 | 30.06 Hz |
| + shared central 640×360 (dashboard on) | 1.00 | 60 | 30.06 Hz (central too) |
| Hawkeye reference central 4624×3472 @10 Hz | **0.61** | 9.8 | central 10.05 Hz, lateral/robot 16.09 Hz |

Video memory peaked at 167 MB with Hawkeye (42 MB nominal). IMU, encoders and LiDAR stayed at 100 / 100 / 10 Hz.
Hawkeye is symmetric but still below real time (a dedicated work item); no run longer than 100 s was made.

## Reference autonomous program

Same code for both teams, independent processes, public SDK only. In the 100 s dashboard match recorded for the
time-lapse both teams completed the stone cycle (yellow released at 28.5 s, blue at 31.0 s, both safe-stopped). In the
previous revision's run yellow's grasp failed. The grasp outcome varies between runs; the cause is a known open item
(dedicated work item, not a blocker).

## Scoring

No scoring system exists in the simulator: the dashboard shows "SCORE NON ÉVALUÉ" ([../dashboard.md](../dashboard.md)).
Dedicated work item, not a blocker.

## Remaining limitations

1. No authoritative score; no rules engine. *(dedicated work item)*
2. Hawkeye 16 MP is not real time (0.61×) and a 100 s run was the longest tried. *(dedicated work item)*
3. Grasp failures of the autonomous program vary between runs. *(dedicated work item)*
4. Residual delivery-latency asymmetry between teams: yellow's camera frames 7–9 ms later (nominal), ~40 ms (Hawkeye).
5. "Delivered" is measured at the program's socket; later SDK-queue drops and a program that stops reading but keeps its receiver thread are not seen.
6. Dashboard: layout below 1000 px width not rechecked after the compaction; overlays the 3D view; zoom test calls the click handler rather than a mouse click; motor feedback (setpoint, measured speed, saturation) is shown from simulator data but not exposed in the SDK.
7. Same-user processes are not isolated (tokens are capabilities); no evaluation channel in dual mode.
8. FPS/CPU figures are single runs; the Hawkeye run was at load 7.7.

## Artefacts

`screenshots/` (1280×720 five cameras, sensors frozen, recovered, F1, F2, zoom, folded section, hung program, Hawkeye) ·
`match_dashboard_timelapse_10x.mp4` (reference match, shared central camera on, one frame per simulated second at 10 fps) ·
`data/` (per-scenario program reports and machine load, `summary.json`, self-test results, pre-fix symmetry data) ·
[PR7-REDUNDANCY.md](PR7-REDUNDANCY.md) · [developer guide](../MATCH-DEVELOPER-GUIDE.md) · [SDK reference](../MATCH-SDK-REFERENCE.md).

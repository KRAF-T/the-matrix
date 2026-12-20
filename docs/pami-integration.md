# PAMI douve V1 and team station (first version, yellow only)

Integration of [PAMI-DOUVE-V1](../../PAMI-DOUVE-V1/INTEGRATION_SIMULATION.md) in the match simulator: PAMI bodies
in Godot, a separate control program per PAMI, and a separate **team station** program ("moteur de calcul
central") that sees the table through the team's fixed cameras and chooses each PAMI's path. Only the yellow
team has PAMIs in this version; the code is written in the team frame so the blue side is a configuration step.

Status: development tool. All PAMI physical values are the unmeasured assumptions of
`PAMI-DOUVE-V1/simulation_pami_v1.json`, copied into [`pami_profiles.json`](../pami_profiles.json).

## Run

```sh
# headless, station without cameras (fast check, ~100 s wall)
python3 match_supervisor.py examples/pami_match/supervisor-headless.json
# graphical, dashboard, station with the fixed cameras (needs OpenCV in .venv)
python3 match_supervisor.py examples/pami_match/supervisor.json
# offline tests
python3 -m unittest tests.python.test_pami tests.python.test_pami_protocol
# nominal and stress match series (wheel error, lossy radio, radio outage, no-return, hardware lab, cameras)
.venv/bin/python -m examples.pami_match.series --out runs/pami-series
```

The supervisor starts Godot, the main yellow program (`examples/pami_match/idle_robot.py`: starts the match and
stays home; replace it with a real strategy), one `pami.main` process per PAMI and one `team_station.main`. Logs go
to `runs/pami*/` (JSONL). The final score line contains a `pami` section per team.

## Starting point and objectives (from the playmat and rules E.4)

Read from `docs/official/Eurobot-2027/playmat/table.svg`, layer `PAMI`; stored once in
[`autonomy/field.py`](../autonomy/field.py) (world frame = yellow team frame).

| Item | World frame (m) | Source |
|---|---|---|
| Yellow écurie "far" | x 0.70…1.00, y 1.30…1.50 (300 × 200 mm, line included) | `zone_depart_jaune` |
| Yellow écurie "near" (audience side) | x −1.00…−0.70, y 1.30…1.50 | `zone_depart_jaune` |
| Blue castle douves (yellow targets) | 400 × 200 mm, centres (0.571, −0.679) axis 45°, (0, −0.450) axis along x, (−0.571, −0.679) axis −45° | navy rectangles |
| Yellow castle douves | the same rotated by π | |

Rules applied: the PAMI waits in its écurie; leaving it before 85 s removes it from the table; **5 points per
distinct opponent douve** occupied (any part of the vertical projection, lines included) at 100 s; no attack or
projectile here.

Prepared paths ([`pami/paths.py`](../pami/paths.py), team frame): each PAMI starts on the corridor line x = ±0.765,
13.5 mm inside its écurie line, facing the castle, and has three paths, one per opponent douve:

| Path | Length | Waypoints after the start pose |
|---|---|---|
| `far/opp_far` | 2.13 m | (0.765, −0.40) → (0.60, −0.64) |
| `far/opp_centre` | 2.35 m | (0.765, −0.22) → (0.12, −0.44) |
| `far/opp_near` | 3.23 m | (0.765, −0.24) → (−0.30, −0.24) → (−0.56, −0.64) |
| `near/*` | | the same mirrored about x = 0 |

`opp_far` / `opp_centre` / `opp_near` name the opponent douves by side in the team frame, so they mean the same
for both teams. Why x = 0.765: at the écurie centre (x = 0.85) the PAMI is in line with the faces of the quarry
stones along the long edge (x = 0.865), and the 2° beam stopped on them at the first heading deviation (observed in
simulation).

## Architecture

```
 pami.main (pami_1)   pami.main (pami_2)       team_station.main                main robot program
   │ PamiLink 8780       │ PamiLink 8781          │ StationLink 8790 + cameras 8791   │ match_sdk 8766/8765
   └──────────┬──────────┴───────────┬────────────┘                                 │
              │      radio (sim latency/loss)                                       │
           Godot: pami_fleet.gd (bodies, drive, encoders, TF-Luna, rules, radio, endpoints) · arena.gd
                  camera_stream.gd: the team's fixed-camera captures re-served to the station (no extra render)
              │ supervisor only: final PAMI poses → autonomy.scoring.score_pamis
```

* **`pami_fleet.gd`** (enabled by `simulation.pami` in the sensor config, see
  [`examples/configs/pami-yellow.json`](../examples/configs/pami-yellow.json)): two-wheel differential drive with
  per-wheel ramps (0.6 m/s², 1 m/s² braking, 0.6 m/s), per-episode wheel radius error, collision box 96 × 103 mm,
  light push on stones (2 N cap, assumption); TF-Luna as a horizontal fan of 3 rays within 2° at 46 mm; rule
  enforcement; radio queue; endpoints. Requires a two-robot session (`--dual-robot` or `--dual-idle`).
* **PAMI endpoint** (one port per PAMI): `hello` (id, écurie, nominal profile), `status`, `wheels` (left/right wheel
  speed in m/s, 0.2 s simulated watchdog), `stop`, `samples` (drains encoders, range samples, radio), `radio_send`.
* **Station endpoint**: `hello` (PAMI ids, camera ids), `status`, `calibrations` (fixed cameras only),
  `radio_send` (to a PAMI id or `all`), `samples` (radio). Station images: EVT5 stream on its own port, latest frame
  only (a slow station drops frames instead of slowing the match).
* **`pami/`** (on-board program, [`controller.py`](../pami/controller.py) is transport-free): applies the latest
  versioned assignment it receives (a path or "stay home"), acks it, leaves at 85.25 s, pure pursuit on the
  polyline (look-ahead 0.15 m, pivot above 0.9 rad), stops at 0.40 m, resumes after 0.5 s beyond 0.55 m on the same
  path, stops on stale (> 0.15 s), invalid or not-known-clear range data, zero output from 99.8 s. Telemetry to the
  station at 2 Hz. Never plans a detour. The radio is best effort: a failed send never stops the PAMI.
* **`team_station/`**: a [`WorldModel`](../team_station/observations.py) fed by **observation sources**: analysed
  observations (kind, world position, acquisition time) plus a **coverage** (what the source can currently see).
  The only source today, [`perception.py`](../team_station/perception.py), analyses the fixed-camera JPEGs locally
  and turns robot plates (ArUco 1 and 6) into obstacle discs (radius 0.21 m, forgotten after 1 s).
  [`selection.py`](../team_station/selection.py) keeps paths whose swept band clears every obstacle, marks each
  path `blocked`, `free` (entirely observed) or `unknown`, and picks the assignment with the most **distinct**
  douves, then the fewest unknown paths, then the shortest total length (a second PAMI in an already targeted
  douve is not sent). The choice is re-evaluated every 0.5 s from 80 s and can change until 85 s; the current
  versions are resent until acknowledged, up to 85.2 s.

### Choices made for the open points of the transfer file

| Point | Choice in this version |
|---|---|
| Encoders, 617.4 counts/rev | integer x4 counts of the **motor shaft** (12/rev) + gear ratio 51.45 as calibration; no rounding to 617. New `motor_encoders` sample, not `WheelEncoderSample` |
| TF-Luna vs `LidarScan` | dedicated `range_front` sample with `status` ∈ `valid`, `no_return`, `below_min_range`, `invalid`; `distance_m` only when valid; 20 Hz, 0.05 s latency, σ 0.02 m, 1 cm resolution, 1 % invalid |
| No-return semantics | policy flag `no_return_is_clear` (default true, `--no-return-blocks` to invert). When false, a `no_return` frame means "not known to be clear": the PAMI stops at once, **also when already moving**, and moves again on the next frame that shows the way clear (an obstacle hysteresis in progress restarts its 0.5 s clear timer). In the simulator the 70 mm borders are always within 8 m, so `no_return` hardly occurs on the table; **still to be measured on hardware** |
| Identity | per-PAMI `owner_id` `yellow/pami_N`, sequences per sensor, session id; one process and one port per PAMI |
| Comms loss | radio latency 0.02 s, loss 0 by default; jitter (reordering), duplication and outage windows are configurable (`simulation.pami.radio`). A PAMI keeps the last assignment it received. With **none at all** by 85.25 s it follows its on-board default plan (`far/opp_far`, `near/opp_near`: two distinct douves); `--no-autonomous-fallback` keeps it home instead, `--fallback-path` picks another path. An explicit "stay home" from the station is obeyed |
| Selection | station with a perception source, decision window 80–85 s, versioned assignments (path or stay home) per PAMI, resent every 0.3 s until the matching ack, up to 85.2 s; no oracle, no ground truth |
| Unknown vs free | a path is `free` only if every point (every 5 cm) is observed by a source with a recent frame; otherwise `unknown`. `--unknown-policy allow` (default) still uses unknown paths, ranked after observed-free ones for the same score; `avoid` never uses them. Without perception every path is unknown |
| Ground truth | final PAMI poses only through the supervisor (`final_state`), never on PAMI/station links; enforced by `NoGroundTruthTest` |

## Assignment protocol (station ↔ PAMI)

[`pami/assignment.py`](../pami/assignment.py), shared by both programs. Every decision has a version
`[decided_at_s, seq]` (match time, station counter: monotonic across a station restart).

| Message | Direction | Meaning |
|---|---|---|
| `{"type": "assign", "version": [t, n], "path_id": "far/opp_far" \| null}` | station → PAMI | latest decision for this PAMI; `null` = stay home (revokes an earlier path) |
| `{"type": "ack", "version", "path_id"}` | PAMI → station | applied, or the same version received again |
| `{"type": "nack", "version", "path_id", "reason"}` | PAMI → station | refused: `unknown path for this écurie`, `already running`, `expired` (> 2 s in flight), `malformed`, `conflicting version` |
| `{"type": "stale", "version", "current"}` | PAMI → station | older than the version it holds (late, reordered or duplicated copy): ignored |

The PAMI applies only a **newer** version, so a late copy of an old path can never bring it back after a
revocation. The station resends the current version until an ack with the **same version and path** arrives;
acks of older versions, duplicates and mismatches are counted, never taken as confirmation. A decision still
unconfirmed at 85.2 s is logged (`unconfirmed`): the station then knows that PAMI acts on an earlier decision or
on its default plan. Abort messages are unchanged.

## Perception input of the station

The station does not depend on the video stream: [`team_station/observations.py`](../team_station/observations.py)
defines `AnalysedObservation` (kind, world x/y, acquisition time, source, radius, identity, σ) and the
`ObservationSource` interface (`poll`, `coverage`, `describe`, `close`). Sources:

- `--perception beacons` (default `auto` when the supervisor provides the beacons): `team_station/beacons.py`
  receives the `beacon-observation/2` batches of the team's beacon computers (DISTRIBUTED-PERCEPTION-001) on
  `MATRIX_STATION_BEACON_PORT` with `MATRIX_STATION_BEACON_KEY`; no image reaches the station;
- `--perception cameras`: the previous local analysis of the fixed-camera JPEGs;
- `PushSource` for any other transport; `from_beacon_observation` maps one `beacon-observation/2` record.

Each point of a path is **visible**, **occluded** (in a beacon's view but hidden right now behind a detected
robot or a masked image area) or **unknown** (no source covers it). Path status: blocked > occluded > unknown >
free; `--unknown-policy avoid` never uses an occluded or unknown path. Interfaces:
[distributed-perception.md](distributed-perception.md) § 2.5 and § 4.1; two-team match results:
[validation/DISTRIBUTED-PERCEPTION-001.md](validation/DISTRIBUTED-PERCEPTION-001.md) § 6.

## Results (idle opponent; `examples/pami_match/series.py`, after merging main with the hardware lab)

Run on 2026-12-20, one match per line, headless except `cameras`; the station has no perception unless stated.

| Case | Setup | PAMI points | What happened |
|---|---|---|---|
| nominal | wheel radius error σ 0.2 %, perfect radio | **10** | both assignments acknowledged at the first send; both PAMIs arrive in two distinct douves |
| wheel_stress_s11/12/13 | σ 1 % per wheel (uncalibrated value of the transfer file), seeds 11–13 | **5** each | as before: one PAMI arrives, the other drifts after ~1 m and stays stopped on quarry stones |
| radio_stress_s11/s12 | 30 % loss, 30 % duplicates, 0–0.3 s jitter (reordering) | **10** each | 117–125 of ~400 messages lost, 78–86 duplicated; 1–2 resends, all assignments confirmed; duplicated acks recognised as such |
| radio_outage | radio down for the whole match | **10** | nothing delivered; the station logs both decisions as `unconfirmed`; both PAMIs leave at 85.25 s on their on-board default plan |
| no_return_blocks | `--no-return-blocks` on both PAMIs | **10** | no `no_return` frame on the table (borders always in range): same run as nominal |
| avoid_unknown | `--unknown-policy avoid`, no perception | **0** | every path is unknown, so the station sends "stay home" to both; both PAMIs hold (no fallback after an explicit decision) |
| hardware_lab | `--experimental-range-sensors --experimental-stack-gripper` + `experimental_hardware`, main robot polling | **10** | front_range 999, front_tof 999, front_contact 1998 samples during the match; PAMIs unaffected |
| cameras | graphical, station analysing the fixed cameras | **10** | 2992 frame groups, own robot located; **no path is entirely observed** by the yellow central + lateral cameras (4–66 % unknown per path), so all paths are `unknown` and the default `allow` policy is needed |

The `unknown_stop` events in the PAMI logs come from the simulated 1 % invalid TF-Luna frames: a one-frame stop
(50 ms) each, as before; they are now logged.

Tests: `tests/python/test_pami.py` (16) and `tests/python/test_pami_protocol.py` (25): revocation, newer-only
versions, duplicates, stale and expired copies, refusal after departure, station resend and ack checks (including
a JSON round trip with an unrounded time and a float sequence, which a match revealed), 40 random lossy-radio
scenarios (loss, duplication, reordering, outage), no-return stop while moving and during hysteresis, on-board
fallback and explicit stay-home, unknown vs observed-free selection, analysed-observation input and the beacon
record mapping, camera coverage. Full Python suite, the 62 Godot regressions and the two opt-in integration tests
pass.

## Limitations and next steps

* **Odometry drift is the main risk**: encoders alone, no absolute correction. With an uncalibrated wheel diameter
  mismatch the heading drifts by about Δr/r × distance / track ≈ 0.1 rad per metre for 1 %. Options to decide:
  calibrate the wheel diameters, or give the PAMI a marker so the station can send pose corrections by radio.
* The station perceives robots only. Stones moved during the match, other PAMIs and robots without a visible
  plate are not perceived. Coverage marks what a camera could see, not what is hidden behind another object, and
  checks the path centre line only (not the whole swept band).
* With the yellow fixed cameras alone, no PAMI path is fully observed: `avoid` keeps every PAMI home. Better
  coverage (beacon placement, DISTRIBUTED-PERCEPTION-001) is needed before unknown paths can be refused.
* A revocation that the radio never delivers cannot be honoured; the station knows it (`unconfirmed`), nothing
  more. The on-board default plan is a choice made here (radio loss must not cost the PAMI points); the hardware
  team may prefer `--no-autonomous-fallback`.
* Collisions remain planar; a main robot is blocked by a PAMI (it does not push it); the PAMI pushes stones with a
  capped impulse; no tipping, no ball caster, no motor current.
* The TF-Luna cone is a horizontal fan (no vertical spread), one return = the nearest hit; reflectivity, multipath
  and correlated noise are not modelled.
* Blue PAMIs, PAMI attacks and projectiles, dashboard widgets for the PAMIs and recording/replay of the PAMI
  streams are not done yet.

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
python3 -m unittest tests.python.test_pami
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
* **`pami/`** (on-board program, [`controller.py`](../pami/controller.py) is transport-free): waits for a `path`
  message, acks it, leaves at 85.25 s, pure pursuit on the polyline (look-ahead 0.15 m, pivot above 0.9 rad),
  stops at 0.40 m, resumes after 0.5 s beyond 0.55 m on the same path, stops on stale (> 0.15 s) or invalid range
  data, zero output from 99.8 s. Telemetry to the station at 2 Hz. Never plans a detour.
* **`team_station/`**: [`perception.py`](../team_station/perception.py) finds the robots' identification plates
  (ArUco 1 and 6) in the fixed cameras and turns them into obstacle discs (radius 0.21 m, forgotten after 1 s);
  [`selection.py`](../team_station/selection.py) keeps paths whose swept band clears every obstacle and picks the
  assignment with the most **distinct** douves, then the shortest total length (a second PAMI in an already
  targeted douve is not sent). The choice is re-evaluated every 0.5 s from 80 s and can change until 85 s.

### Choices made for the open points of the transfer file

| Point | Choice in this version |
|---|---|
| Encoders, 617.4 counts/rev | integer x4 counts of the **motor shaft** (12/rev) + gear ratio 51.45 as calibration; no rounding to 617. New `motor_encoders` sample, not `WheelEncoderSample` |
| TF-Luna vs `LidarScan` | dedicated `range_front` sample with `status` ∈ `valid`, `no_return`, `below_min_range`, `invalid`; `distance_m` only when valid; 20 Hz, 0.05 s latency, σ 0.02 m, 1 cm resolution, 1 % invalid |
| No-return semantics | policy flag `no_return_is_clear` (default true, `--no-return-blocks` to invert). In the simulator the 70 mm borders are always within 8 m, so `no_return` hardly occurs on the table; **still to be measured on hardware** |
| Identity | per-PAMI `owner_id` `yellow/pami_N`, sequences per sensor, session id; one process and one port per PAMI |
| Comms loss | radio latency 0.02 s, loss 0 by default (configurable). A PAMI without a path stays home unless `--fallback-path` is given (undecided rule, not hidden) |
| Selection | station with the fixed cameras, decision window 80–85 s, ack per PAMI, resend after 0.3 s without ack; no oracle, no ground truth |
| Ground truth | final PAMI poses only through the supervisor (`final_state`), never on PAMI/station links; enforced by `NoGroundTruthTest` |

## Results (idle opponent; headless runs use the station without cameras)

| Profile | Outcome |
|---|---|
| Nominal: wheel radius error σ 0.2 % per wheel (assumed calibrated) | both PAMIs leave at 85.25 s, arrive at 90.9 s in two distinct douves: **10 PAMI points**; final pose 5 cm from the odometric target |
| Stress: σ 1 % per wheel (value of the transfer file, uncalibrated), seeds 11, 12, 13 | in every run one PAMI arrives and the other drifts 8–15 cm sideways and 0.15 rad in heading after ~1 m, then stops for good on quarry stones it now faces: **5 PAMI points** each time |
| Graphical, station with cameras (`supervisor.json`, nominal) | 2998 fixed-camera frame groups received (central + lateral); own robot located at (−0.026, 1.144) vs truth (0, 1.16); the idle opponent in its throne room was **not seen** by either yellow fixed camera; 10 PAMI points |

Unit tests (`tests/python/test_pami.py`, 16 tests): geometry vs config, each path reaches its douve in a
closed-loop model, departure not before release, stop/resume, stale/invalid data, end of match, foreign/late path
rejected, station choices (free table, blocked corridor, blocked douve), scoring (distinct douves, partial overlap,
removed PAMI, wrong team), no ground-truth import.

## Limitations and next steps

* **Odometry drift is the main risk**: encoders alone, no absolute correction. With an uncalibrated wheel diameter
  mismatch the heading drifts by about Δr/r × distance / track ≈ 0.1 rad per metre for 1 %. Options to decide:
  calibrate the wheel diameters, or give the PAMI a marker so the station can send pose corrections by radio.
* The station perceives robots only. Stones moved during the match, other PAMIs and robots without a visible
  plate are not perceived; "unseen" is not "free" for more than 1 s, but nothing else is checked.
* Collisions remain planar; a main robot is blocked by a PAMI (it does not push it); the PAMI pushes stones with a
  capped impulse; no tipping, no ball caster, no motor current.
* The TF-Luna cone is a horizontal fan (no vertical spread), one return = the nearest hit; reflectivity, multipath
  and correlated noise are not modelled.
* Blue PAMIs, PAMI attacks and projectiles, dashboard widgets for the PAMIs and recording/replay of the PAMI
  streams are not done yet.

# Two programs, two identical sensor sets (DUAL-TEAM-SENSOR-SYMMETRY-001)

Two independent match programs each get **their own** cameras, LiDAR, IMU, wheel encoders, motor commands and
gripper, with the same configuration for both teams and no access to the other team's private streams. This page
is the reference for the inventory, ownership, frames, launch, camera configuration and limits. Measurements are in
the [validation report](validation/DUAL-TEAM-SYMMETRY-REPORT.md).

## 1. Inventory and ownership

Both programs use the **same SDK identifiers**. Each program only ever receives the instance that belongs to its
team (the simulator opens one command port, one camera port and one token per team).

| SDK ID | Yellow program | Blue program | Parent frame | Nominal |
|---|---|---|---|---|
| `robot` | on-board yellow camera | on-board blue camera | `robot_base` | 640×360, 30 Hz |
| `lateral` | yellow lateral camera | blue lateral camera | `world` | 640×360, 30 Hz |
| `central` | yellow camera on the central mast | blue camera on the central mast (internal name `central_blue`) | `world` | 640×360, 30 Hz |
| `lidar` | yellow LiDAR | blue LiDAR | `lidar` (= robot) | 450 pts, 10 Hz |
| `imu` | yellow IMU | blue IMU | `imu` | 100 Hz |
| `wheel_encoders` | yellow encoders | blue encoders | `robot_base` | 100 Hz, 1024/rev |
| motors, gripper | yellow robot | blue robot | – | `drive()`, `set_wheels()`, `gripper()` |

Six cameras in all: three yellow, three blue. Defaults are equivalent: same profiles, resolutions, rates, field of
view, effects and configured latencies. Only the random seeds differ (the blue noise seed is offset so the two
programs do not get the same noise realisation). Nothing is shared: no acquisition, no queue, no image.

### The `central_blue` correspondence

The blue central camera exists in the simulator under the name `central_blue` (README, key `5`, `--camera=central_blue`,
`camera_mounts_godot_m.central_blue`, legacy single-robot EVT5 stream and recordings). Programs never see that name
in dual mode: with

```json
"simulation": { "central_camera_owner": "per_team" }
```

the blue stream publishes the `central_blue` camera under the ID **`central`**, with the calibration ID
`sim_central_blue_<W>x<H>_v1` (yellow: `sim_central_<W>x<H>_v1`), so the two calibrations can never be confused.
Frame IDs stay `camera_central` for both. Blue overrides use `simulation.blue_cameras.central`
(`hz`, `enabled`, `noise_seed`, `profile`, `resolution_px`, `jpeg_quality`), like `lateral` and `robot`.
`central_camera_owner` values: `none` (default, central hidden), `yellow`, `blue`, `both` (one shared acquisition) and
`per_team`. Existing values, configurations and recordings are unchanged; single-robot runs keep `central_blue` as a
fourth, optional camera.

## 2. Frames and mount geometry

World frame (right-handed, centre origin, metres): +X away from the audience, +Y towards the yellow side.
Team frame: world for yellow, world rotated by 180° about Z for blue (a **rotation**, not a mirror).
`team_to_world`, `world_to_team` convert (see the developer guide §5).

* `robot`, `lidar`, `imu`, `wheel_encoders`: mounted on the robot, identical in each robot's own frame
  (checked: the two `robot` calibrations are equal).
* **Cameras are assigned by colour.** The 2027 general rules (G.3) give each team its own fixed beacon supports,
  "attribués à l'équipe", three along its **own** end edge, and G.4 puts the shared computing platform on the back edge
  with one part per team colour (the accessory drawing shows a yellow and a blue piece). World +Y is the yellow side, so
  yellow's mast cameras are on the yellow half and blue's on the blue half (an earlier revision of this PR had them
  crossed over, each on the opponent's side).
* `lateral`: **two masts, one per end edge**. Yellow: Godot (−1.594, 0.96, −0.93), world (0.93, 1.594); the blue mount is
  the yellow mount **rotated by 180° about Z**: (1.594, 0.96, 0.93), world (−0.93, −1.594). A program written in the team
  frame sees the same scene from its own side. Checked: `parent_from_optical(blue) = Rz(180°) · parent_from_optical(yellow)`.
* `central`: **one physical mast** on the back edge (two uprights at x = ±0.11 m, Godot z = −1.17). Yellow uses the
  upright over the yellow half, (−0.11, 1.44, −1.12) Godot, blue the other, (0.11, 1.44, −1.12), both aiming at
  (0, 0, 0.08). A 180° rotation would have put the blue camera at z = +1.12, on the audience side of the table, where
  no mast exists. The image is not mirrored: position and viewing direction are mirrored, the optical +X axis is then
  flipped back so that the rotation stays proper (determinant +1). Checked: `t(blue) = M·t(yellow)` and
  `R(blue) = M·R(yellow)·diag(−1,1,1)` with `M = diag(1,−1,1)` in the standard frame; the 180° relation does **not** hold.
* These are the defaults when `central_camera_owner` is `per_team`; the legacy modes keep the prototype mounts
  (yellow `central` at Godot x = +0.11, `lateral` at (1.594, 0.96, 0.93)). Open points: the real support positions
  (the supports are placed from the rules' plan at x = ±0.93 m and 0, not measured) and which platform half is
  which colour on the real table are taken from the rules' drawings, not measured.

### Beacon-support sites (optional, off by default)

Figure 2 of the rules shows three fixed beacon supports on each end edge of the table: two in the corners in the
colour of one team and one in the middle in the other colour. A team therefore has three possible sites: its two corner
supports on its own end edge and the centre support of the opponent's end edge. In the simulator (`per_team`):

| Site | Yellow (world x, y) | Blue (yellow rotated by 180°) | Camera id |
|---|---|---|---|
| own end, corner | +0.93, +1.594 | −0.93, −1.594 | `lateral` (always on) |
| own end, other corner | −0.93, +1.594 | +0.93, −1.594 | `support_a` (optional) |
| opponent's end, centre | 0, −1.594 | 0, +1.594 | `support_b` (optional) |

`support_a` and `support_b` follow the same rules as the other cameras (own token and port, same ID for both teams,
per-team settings under `simulation.cameras` / `simulation.blue_cameras`) and are **disabled by default**: a disabled
site is not built, not rendered, not streamed and not in `robot.inventory()`, so the default profile still has exactly
the six active streams. Enable one with e.g. `"support_a": {"enabled": true, "hz": 10, "resolution_px": [320, 180]}`;
its mast, in the owning team's colour, then appears in the scene and in the LiDAR scan.
`examples/configs/dual-team-all-sites.json` enables both at 320×180, 10 Hz (five streams per team): in a 100 s trial
with the bench programs every program received all its cameras and the dashboard showed five rows per team.
The lateral mast moved from x = ±0.72 to the real corner support (±0.93) so that no site is duplicated. Positions
(≈ 72 mm from the table side) are read off the plan, not measured; which colour holds the corners of a given end is
read off figure 2 and should be confirmed against the physical table.

Reflection and 180° rotation are therefore *not* interchangeable here, and the two pairs follow different rules on
purpose. Consequence for strategies written in the team frame: `robot`, `lateral`, `lidar`, `imu`, `encoders` are
team-frame equivalent; the two `central` views are mirror images (the blue one looks from the other upright of the
same mast), not rotated copies. Use `camera_calibrations['central'].parent_from_optical` (frame `world`) and the
team conversions rather than assuming a view.

Source of truth for positions: `simulation`-independent `physical_provisional.camera_mounts_godot_m` /
`camera_targets_godot_m` in `sensor_config.json` (`central_blue` is now listed explicitly). Values are the
simulator's provisional geometry; confirm them against the real field before relying on them.

## 3. Isolation

What is enforced, in the simulator, per team:

* one command port, one camera port and one 256-bit token per team (`--controller-auth`, always on under the
  supervisor); a token never opens the other team's ports, and a connection without token gets no data;
* every camera frame, LiDAR scan, IMU and encoder sample carries `owner_id`, `match_session_id` and a per-team
  `session_id`; the SDK rejects any frame whose owner is not its own;
* calibrations are served per team; blue's configuration reports blue's own sensor settings;
* the central camera is no longer shared in the demo profile (no shared image, no overwrite relay);
* the match channel offers no ground truth: no absolute pose, no opponent position, no stones, no evaluation or
  camera-truth action (refused with an error; the SDK additionally refuses any reply that contains `odometry`).
  Note: the yellow connection can read the evaluation channel only if Godot is started with `--evaluation`
  (development tooling used with an idle opponent); the demo profile never passes it. Do not use it with match
  programs.
* one program disconnecting (or crashing) stops only its own robot (0.5 s watchdog); the clock, the other robot and
  the other program's streams carry on.

**Scope.** This protects against *planned* cross-access: a program using the SDK, a wrong port or the wrong token.
It is **not a sandbox**. Tokens are capabilities passed in the environment of each child; any process running as the
same OS user can read another process's environment, memory or the simulator's files, open the loopback ports of the
simulator or attach to it. Untrusted or malicious programs need OS-level isolation (separate users or containers),
which this project does not provide. Images of the same table naturally show the other robot when it is in view:
that is the sensor's field of view, not a leak.

## 4. Launch two programs

Install once (developer guide §1), then from the repository root:

```sh
python3 match_supervisor.py examples/match_starter/supervisor-symmetric.json
```

It starts a graphical Godot with the demo profile (`examples/configs/dual-team-symmetry.json`:
`central_camera_owner: "per_team"`, nominal sensors for both teams), the dashboard, and the **same program**
(`examples.match_starter.main`) twice. The supervisor gives each child `MATRIX_TEAM`, its own ports and its own
token. To use your own program, replace the `"yellow"` / `"blue"` commands. By hand:

```sh
godot --path . -- --sensor-foundations --dual-robot --clean --controller-auth --dashboard \
      --sensor-config=res://examples/configs/dual-team-symmetry.json      # terminal 1 (export MATRIX_YELLOW_TOKEN / MATRIX_BLUE_TOKEN)
python3 -m examples.match_starter.main --team yellow                      # terminal 2
python3 -m examples.match_starter.main --team blue                        # terminal 3
```

```python
from match_sdk import MatchRobot
with MatchRobot('blue') as robot:                    # identical code for 'yellow'
    print(robot.inventory())                         # cameras: ('central', 'lateral', 'robot'), lidar, imu, wheel_encoders
    sensors = robot.start_sensors()
    central = sensors.latest('central')              # blue's own mast camera
    print(central.metadata.owner_id, central.calibration_id)   # blue sim_central_blue_640x360_v1
```

## 5. Camera configuration

Per-camera settings are under `simulation.cameras.<id>` (yellow) and `simulation.blue_cameras.<id>` (blue
overrides, inherited from yellow when absent): `hz`, `enabled`, `profile`, `resolution_px`, `jpeg_quality`,
`effects`, `noise_seed`. The nominal profile is 640×360 at 30 Hz. Ready-to-run symmetric profiles in
`examples/configs/`: `dual-team-symmetry.json` (nominal, the demo), `dual-team-reduced.json` (320×180, 30 Hz) and
`dual-team-hawkeye-16mp.json` (all six cameras 4624×3472, 10 Hz, experimental). Blue inherits every yellow camera
setting unless `blue_cameras` overrides it; a one-sided override breaks the symmetry on purpose.

## 6. Dashboard

With `per_team` the dashboard shows the six cameras grouped by team (three per side panel, headed
"CAMÉRAS · 3 · ÉQUIPE JAUNE/BLEUE"), the two LiDARs, IMUs, encoder/motor panels and gripper states. Each camera
distinguishes **captured** (rendered by the simulator) from **delivered** (completely written to the program's
socket) and flags absent (`indisponible`), stale (`PÉRIMÉE`), lagging (`en retard`) and undelivered
(`NON LIVRÉE`) data. See [dashboard.md](dashboard.md).

**1280×720 trade-off.** Three camera rows per panel do not fit at the former thumbnail size, so thumbnails are
88×50 px (were 96×54) and the LiDAR and IMU widgets are 14 px and 6 px shorter. The panel content then fits without
scrolling. Thumbnails are small: click one to enlarge, or use a larger window. A screenshot for human validation is
in `docs/validation/dual-team/dashboard-1280x720.png`.

## 7. Limits

* Defaults only guarantee equivalent *configuration*; measured rates, losses and latencies differ slightly
  between teams (see the report). The yellow and blue streams are served by one simulator process on one machine.
* 16 MP (4624×3472) cameras are experimental and not real time with six cameras (see the report).
* `lateral` mounts are a rotation, `central` mounts a reflection: see §2. Real-field positions are unverified.
* The isolation is not a security boundary (§3). Calibration IDs for `lateral`/`robot` are equal for both teams
  (as before this change); distinguish them by `owner_id` / session, not by calibration ID.
* The supervisor and the recorder write one stream per team and camera; replay checks that each recorded camera
  belongs to its owner.
* No score is computed (see the developer guide).

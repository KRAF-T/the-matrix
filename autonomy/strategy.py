"""Match finite-state machine with bounded retries, timeouts and a safety supervisor.

States: INIT, DEPARTURE, TARGET_SELECTION, APPROACH, ALIGNMENT, GRASP, LIFT,
TRANSPORT, RELEASE, RETURN, SAFE_STOP, plus the supervisory holds OBSTACLE_WAIT,
SENSOR_WAIT and LOCALIZATION_RECOVERY.  The FSM only sees the estimated pose,
perception outputs, actuator feedback and the match clock.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .control import BodyCommand, MotionLimits, PoseController
from .field import (GRIPPER_REACH_M, YELLOW_CONSTRUCTION_ZONES, YELLOW_START_POSE, Zone, quarry, robot_footprint,
                    YELLOW_THRONE_ROOM)
from .geometry import Pose2D, wrap
from .manipulation import GripperSequencer
from .vision import group_columns, robust_stone_estimate

STATES = ("INIT", "DEPARTURE", "TARGET_SELECTION", "APPROACH", "ALIGNMENT", "GRASP", "LIFT", "TRANSPORT",
          "RELEASE", "RETURN", "SAFE_STOP")


@dataclass
class StrategyConfig:
    quarries: list = field(default_factory=lambda: ["q_center_front"])
    drop_zone: str = "wall_centre"
    arrival_pose: tuple = (0.0, 1.32, -math.pi / 2)
    departure_backoff_m: float = 0.16
    observe_distance_m: float = 0.55
    align_distance_m: float = 0.40
    grasp_distance_m: float = GRIPPER_REACH_M
    backoff_distance_m: float = 0.45
    observe_window_s: float = 0.6
    align_window_s: float = 0.45
    align_lateral_tol_m: float = 0.0015
    # A 320 mm stone between jaws with ~3 mm clearance per side tolerates only about
    # 1 deg of yaw (the simulator's own grasp check accepts 5.7 deg, but the jaws
    # collide first).  Within this tolerance the measured residual is still applied.
    align_yaw_tol_rad: float = math.radians(1.5)
    align_distance_tol_m: float = 0.01
    vision_yaw_sigma_rad: float = math.radians(3.0)    # face-normal yaw, one stationary view
    quarry_yaw_sigma_rad: float = math.radians(0.5)    # stones still in a quarry vs the map
    stone_moved_yaw_rad: float = math.radians(10.0)
    max_align_iterations: int = 5
    max_grasp_attempts: int = 2
    max_observation_retries: int = 2
    quarry_gate_m: float = 0.25
    grasp_policy: str = "simulated_holding"     # or "jaw_and_vision"
    return_time_s: float = 78.0
    final_stop_time_s: float = 98.0
    gyro_bias_window_s: float = 0.5
    encoder_stale_s: float = 0.25
    imu_stale_s: float = 0.25
    camera_stale_s: float = 0.6
    blind_wait_s: float = 15.0      # wait this long when no stone marker at all is visible (occlusion)
    stale_abort_s: float = 2.0
    obstacle_abort_s: float = 8.0
    localization_wait_s: float = 3.0
    range_final_mode: str = "off"
    timeouts: dict = field(default_factory=lambda: {
        "INIT": 3.0, "DEPARTURE": 12.0, "TARGET_SELECTION": 12.0, "APPROACH": 12.0, "ALIGNMENT": 18.0,
        "GRASP": 4.0, "LIFT": 5.0, "TRANSPORT": 15.0, "RELEASE": 8.0, "RETURN": 20.0})


@dataclass
class Context:
    """Everything the FSM may read at one tick (no ground truth)."""
    t: float                       # match clock (simulation time from the bridge)
    estimate: object               # EstimateSnapshot
    estimator: object              # StateEstimator (pose_at for camera timestamps)
    stone_observations: list       # recent StoneObservation (robot_base) with frame times
    robot_camera_time: float | None
    last_encoder_time: float | None
    last_imu_time: float | None
    lidar: object                  # LidarPerception
    gripper: GripperSequencer
    beacon_fix_time: float | None = None
    camera_obstructed: bool = False      # onboard camera view blocked (low-texture centre)
    hardware_samples: list = field(default_factory=list)
    hardware_descriptors: list = field(default_factory=list)
    opponents: list = field(default_factory=list)      # (x, y) of opponent robots seen by the beacons, team frame


class MatchStrategy:
    def __init__(self, config: StrategyConfig, log):
        self.cfg = config
        self.log = log
        self.state = "INIT"
        self.state_since = 0.0
        self.substep = 0
        self.ctrl = PoseController()
        self.hold_reason: str | None = None
        self.hold_since: float | None = None
        self.result = {"grasp_success": False, "release_done": False, "returned": False, "failure": None,
                       "first_failure": None, "transitions": 0, "obstacle_holds": 0, "sensor_holds": 0,
                       "localization_holds": 0, "retries": {}, "alignment": [], "placement_estimate": None}
        self.target = None            # dict: world stone estimate + approach geometry
        self.quarry_index = 0
        self.observation_retry = 0
        self.align_iter = 0
        self.grasp_attempts = 0
        self.buffer: list = []
        self.window_start = None
        self.bias_done = False
        self.imu_degraded = False
        self.blind_since = None       # TARGET_SELECTION: no stone marker seen at all since
        self.drop_zone = next(z for z in YELLOW_CONSTRUCTION_ZONES if z.name == config.drop_zone)
        self.commanded = BodyCommand()
        self._last_tick = None
        self.slow = MotionLimits(max_speed=0.06, max_turn=0.3, accel=0.3, pos_tolerance=0.0015, yaw_tolerance=0.006,
                                 min_speed=0.008, min_turn=0.03, settle_s=0.25, k_pos=1.5, k_yaw=2.0)
        self.normal = MotionLimits()
        self.precise = MotionLimits(max_speed=0.15, max_turn=1.0, accel=0.4, pos_tolerance=0.004, yaw_tolerance=0.01,
                                    settle_s=0.2)
        self.carry = MotionLimits(max_speed=0.18, max_turn=0.6, accel=0.3, pos_tolerance=0.006, yaw_tolerance=0.01,
                                  settle_s=0.2)

    # -- bookkeeping -----------------------------------------------------------------
    def transition(self, new, t, reason=""):
        self.log("transition", t=t, previous=self.state, state=new, reason=reason)
        self.state, self.state_since, self.substep = new, t, 0
        self.buffer, self.window_start = [], None
        self.ctrl.reset()
        self.result["transitions"] += 1

    def fail(self, t, kind, detail, next_state="RETURN"):
        failure = {"t": t, "state": self.state, "kind": kind, "detail": detail}
        self.log("failure", **failure)
        if self.result["first_failure"] is None:
            self.result["first_failure"] = failure
        self.result["failure"] = failure
        self.transition(next_state, t, f"{kind}: {detail}")

    def retry(self, key):
        self.result["retries"][key] = self.result["retries"].get(key, 0) + 1

    def elapsed(self, t):
        return t - self.state_since

    def goto(self, ctx, goal: Pose2D, limits=None, rotate_first=False):
        if self.ctrl.goal is None or self.ctrl.goal != goal:
            self.ctrl.set_goal(goal, rotate_first, limits or self.normal)
        return self.ctrl.step(ctx.estimate.pose, ctx.t, ctx.estimate.time_s)

    # -- supervisor ----------------------------------------------------------------------
    def supervise(self, ctx: Context, proposed: BodyCommand) -> BodyCommand:
        cfg, t = self.cfg, ctx.t
        if self.state == "SAFE_STOP":
            return BodyCommand()
        if t >= cfg.final_stop_time_s:
            self.transition("SAFE_STOP", t, "match end guard")
            return BodyCommand()
        if t >= cfg.return_time_s and self.state not in ("RETURN", "RELEASE", "SAFE_STOP", "INIT"):
            self.fail(t, "time", "return deadline reached before task completion")
            return BodyCommand()
        reason = None
        enc_age = None if ctx.last_encoder_time is None else t - ctx.last_encoder_time
        imu_age = None if ctx.last_imu_time is None else t - ctx.last_imu_time
        if self.state != "INIT" and (enc_age is None or enc_age > cfg.encoder_stale_s):
            # Without wheel odometry there is no translation estimate: hold, then stop.
            reason = f"encoders stale ({enc_age})"
        if reason:
            return self._hold(ctx, "sensor", reason, cfg.stale_abort_s, "SAFE_STOP")
        # A late or missing IMU only degrades heading: the estimator falls back to wheel
        # heading (with growing sigma_yaw) and motion continues at reduced speed.
        imu_degraded = self.state != "INIT" and (imu_age is None or imu_age > cfg.imu_stale_s)
        if imu_degraded != self.imu_degraded:
            self.log("imu_degraded" if imu_degraded else "imu_recovered", t=t, age=imu_age, state=self.state)
            self.imu_degraded = imu_degraded
            if imu_degraded:
                self.result["imu_degraded_events"] = self.result.get("imu_degraded_events", 0) + 1
        if ctx.estimate.confidence == "lost" and self.state not in ("INIT",):
            return self._hold(ctx, "localization", f"sigma_xy={ctx.estimate.sigma_xy:.3f} sigma_yaw={ctx.estimate.sigma_yaw:.3f}",
                              cfg.localization_wait_s, "SAFE_STOP")
        if not proposed.is_zero:
            from . import control
            hits = ctx.lidar.blocking(ctx.estimate.pose, proposed.vx, proposed.vy, proposed.wz,
                                      max_speed=control.MAX_LINEAR_M_S)
            if hits:
                tr, lx, ly = hits[0]
                return self._hold(ctx, "obstacle", f"track {tr.track_id} at robot ({lx:.2f},{ly:.2f})",
                                  cfg.obstacle_abort_s, "RETURN" if self.state != "RETURN" else "SAFE_STOP")
        if self.hold_reason is not None:
            self.log("hold_end", t=t, kind=self.hold_reason, duration=t - self.hold_since)
            self.hold_reason = self.hold_since = None
            self.ctrl.reset()
        if ctx.estimate.confidence == "degraded" or self.imu_degraded:
            proposed = BodyCommand(proposed.vx * 0.6, proposed.vy * 0.6, proposed.wz * 0.7)
        return proposed

    def _hold(self, ctx, kind, detail, abort_after, abort_state):
        t = ctx.t
        if self.hold_reason != kind:
            self.hold_reason, self.hold_since = kind, t
            self.result[{"sensor": "sensor_holds", "localization": "localization_holds", "obstacle": "obstacle_holds"}[kind]] += 1
            self.log("hold_start", t=t, kind=kind, detail=detail, state=self.state)
        # Freeze the state's own timeout while holding.
        if self._last_tick is not None:
            self.state_since += max(0.0, t - self._last_tick)
        if t - self.hold_since > abort_after:
            self.hold_reason = self.hold_since = None
            self.fail(t, kind, f"held {abort_after:.1f}s: {detail}", abort_state)
        self.ctrl.reset()
        return BodyCommand()

    # -- main step -----------------------------------------------------------------------
    def step(self, ctx: Context) -> BodyCommand:
        t = ctx.t
        if self._last_tick is None:
            self._last_tick = t
        timeout = self.cfg.timeouts.get(self.state)
        if timeout is not None and self.hold_reason is None and self.elapsed(t) > timeout:
            nxt = "SAFE_STOP" if self.state == "RETURN" else "RETURN"
            self.fail(t, "timeout", f"{self.state} exceeded {timeout:.1f}s", nxt)
        handler = getattr(self, "state_" + self.state.lower())
        proposed = handler(ctx) or BodyCommand()
        cmd = self.supervise(ctx, proposed)
        self.commanded = cmd
        self._last_tick = t
        return cmd

    # -- states ------------------------------------------------------------------------
    def state_init(self, ctx):
        # Wait for fresh odometry/IMU, estimate gyro bias while stationary, prepare gripper.
        if self.substep == 0:
            ctx.gripper.issue("open", ctx.t)
            self.substep = 1
        if ctx.last_encoder_time is None or ctx.last_imu_time is None:
            return None
        if self.elapsed(ctx.t) >= self.cfg.gyro_bias_window_s:
            self.transition("DEPARTURE", ctx.t, "sensors fresh, gyro bias estimated")
        return None

    def state_departure(self, ctx):
        s = YELLOW_START_POSE
        q = quarry(self.cfg.quarries[self.quarry_index])
        approach_yaw = self._approach_yaw(q)
        if self.substep == 0:
            back = Pose2D(s.x - math.cos(s.yaw) * self.cfg.departure_backoff_m,
                          s.y - math.sin(s.yaw) * self.cfg.departure_backoff_m, s.yaw)
            cmd, done = self.goto(ctx, back, self.precise)
            if done:
                self.substep = 1
                self.ctrl.goal = back
            return cmd
        if self.substep == 1:
            back = self.ctrl.goal
            cmd, done = self.goto(ctx, Pose2D(back.x, back.y, approach_yaw), self.precise)
            if done:
                self.transition("TARGET_SELECTION", ctx.t, "departed start area")
            return cmd

    def _approach_yaw(self, q):
        # Approach perpendicular to the stones' long axis, from the yellow (+y) side when possible.
        n_yaw = q.long_axis_yaw + math.pi / 2
        n = (math.cos(n_yaw), math.sin(n_yaw))
        if n[1] < 0 or (abs(n[1]) < 1e-6 and n[0] < 0):
            n_yaw += math.pi
        return wrap(n_yaw + math.pi)  # robot faces against the outward normal

    def state_target_selection(self, ctx):
        q = quarry(self.cfg.quarries[self.quarry_index])
        yaw = self._approach_yaw(q)
        lateral = [0.0, 0.10, -0.10][min(self.observation_retry, 2)]
        n = (-math.cos(yaw), -math.sin(yaw))
        side = (-n[1], n[0])
        goal = Pose2D(q.center[0] + n[0] * self.cfg.observe_distance_m + side[0] * lateral,
                      q.center[1] + n[1] * self.cfg.observe_distance_m + side[1] * lateral, yaw)
        if self.substep == 0:
            cmd, done = self.goto(ctx, goal, self.normal)
            if done:
                self.substep, self.window_start, self.buffer = 1, ctx.t, []
                ctx.gripper.issue("level3", ctx.t)
            return cmd
        # Observe while stationary.
        if ctx.robot_camera_time is None or ctx.t - ctx.robot_camera_time > self.cfg.camera_stale_s:
            return None  # camera stale: wait (state timeout bounds this)
        self.buffer.extend(o for o in ctx.stone_observations if o.time_s >= self.window_start)
        if ctx.t - self.window_start < self.cfg.observe_window_s:
            return None
        world = []
        for o in self.buffer:
            p = ctx.estimator.pose_at(o.time_s)
            c = p.compose(o.center[0], o.center[1])
            world.append(_world_obs(o, p, c))
        cols = [c for c in group_columns(world) if math.hypot(c.center_xy[0] - q.center[0], c.center_xy[1] - q.center[1]) < self.cfg.quarry_gate_m]
        self.log("selection", t=ctx.t, quarry=q.name, observations=len(self.buffer),
                 columns=[{"x": float(c.center_xy[0]), "y": float(c.center_xy[1]), "top_level": c.top_level,
                           "n": len(c.observations)} for c in cols])
        best = None
        for c in sorted(cols, key=lambda c: -c.top_level):
            # Only the highest level seen in the column is accessible; if its pose is not
            # measurable (ambiguous/occluded), do not fall back to a lower stone.
            est = robust_stone_estimate(c.top())
            if est is not None and est["count"] >= 3 and est["spread_m"] < 0.03 and est["level"] == c.top_level:
                best = (c, est)
                break
        if best is None and ctx.t - self.window_start < 3 * self.cfg.observe_window_s:
            return None    # keep observing a little longer before retrying elsewhere
        if best is None and not cols and ctx.camera_obstructed:
            # No stone where the quarry should be *and* the view is obstructed: wait for
            # the view to clear (state timeout restarted) for a bounded time before
            # counting a retry.  An empty quarry with a clear view is retried at once.
            if self.blind_since is None:
                self.blind_since = ctx.t
                self.log("camera_blind", t=ctx.t, quarry=q.name)
            if ctx.t - self.blind_since < self.cfg.blind_wait_s:
                self.state_since = ctx.t
                self.window_start, self.buffer = ctx.t, []
                return None
        if self.blind_since is not None:
            self.log("camera_blind_end", t=ctx.t, duration=ctx.t - self.blind_since, observations=len(self.buffer))
            self.blind_since = None
        if best is None:
            self.observation_retry += 1
            self.retry("observation")
            self.state_since = ctx.t     # each bounded re-observation gets its own budget
            if self.observation_retry > self.cfg.max_observation_retries:
                self.quarry_index += 1
                self.observation_retry = 0
                if self.quarry_index >= len(self.cfg.quarries):
                    self.fail(ctx.t, "perception", "no accessible stone found")
                    return None
            self.substep = 0
            self.ctrl.goal = None
            return None
        c, est = best
        nrm = est["normal"][:2] / max(np.linalg.norm(est["normal"][:2]), 1e-9)
        self.target = {"quarry": q.name, "center": est["center"].tolist(), "level": est["level"],
                       "long_axis_yaw": est["long_axis_yaw"], "normal": nrm.tolist(), "observations": est["count"]}
        self.log("target", t=ctx.t, **self.target)
        lvl = max(1, min(3, est["level"]))
        ctx.gripper.issue(f"level{lvl}", ctx.t)
        self.transition("APPROACH", ctx.t, f"top stone level {lvl} at ({est['center'][0]:.3f},{est['center'][1]:.3f})")
        return None

    def _standoff(self, center_xy, normal_xy, distance):
        yaw = math.atan2(-normal_xy[1], -normal_xy[0])
        return Pose2D(center_xy[0] + normal_xy[0] * distance, center_xy[1] + normal_xy[1] * distance, yaw)

    def state_approach(self, ctx):
        goal = self._standoff(self.target["center"], self.target["normal"], self.cfg.align_distance_m)
        cmd, done = self.goto(ctx, goal, self.normal)
        if done:
            self.align_iter = 0
            self.transition("ALIGNMENT", ctx.t, "reached alignment standoff")
        return cmd

    def _relative_stone(self, ctx):
        """Robust estimate of the target stone in robot_base from a stationary window."""
        if not any(o.face == "side" for o in self.buffer):
            return None
        # Keep observations near the expected stone (in front, close to the axis).
        expect = ctx.estimate.pose.to_local(*self.target["center"][:2])
        near_all = [o for o in self.buffer if math.hypot(o.center[0] - expect[0], o.center[1] - expect[1]) < 0.12]
        lvl = max((o.level for o in near_all), default=0)
        top = [o for o in near_all if o.level == lvl]
        est = robust_stone_estimate(top)
        if est is not None:
            est["top_level"] = lvl
        return est

    def _fuse_relative_yaw(self, ctx, pose, rel_vis):
        """Relative yaw to the stone face: vision fused with the static-map prior.

        A single 80 mm marker at 0.4 m gives the face normal to only about 2-4 deg
        (IPPE ambiguity, correlated while the robot is still), whereas a stone still
        in its quarry is aligned with the map and the gyro heading is good to well
        under a degree.  The map prior is used when the two agree; if they disagree
        by more than ``stone_moved_yaw_rad`` the stone has been moved and only
        vision is used.
        """
        cfg = self.cfg
        q = quarry(self.target["quarry"]) if self.target and self.target.get("quarry") else None
        if q is None:
            return rel_vis, "vision"
        facing = pose.yaw + rel_vis
        cands = [wrap(q.long_axis_yaw + math.pi / 2), wrap(q.long_axis_yaw - math.pi / 2)]
        map_yaw = min(cands, key=lambda y: abs(wrap(y - facing)))
        rel_map = wrap(map_yaw - pose.yaw)
        if abs(wrap(rel_map - rel_vis)) > cfg.stone_moved_yaw_rad:
            return rel_vis, "vision (stone moved)"
        sm2 = ctx.estimate.sigma_yaw ** 2 + cfg.quarry_yaw_sigma_rad ** 2
        sv2 = cfg.vision_yaw_sigma_rad ** 2
        w = sv2 / (sv2 + sm2)
        return wrap(rel_vis + w * wrap(rel_map - rel_vis)), f"map+vision (w_map={w:.2f})"

    def state_alignment(self, ctx):
        cfg = self.cfg
        if self.substep == 0:      # measure
            if self.window_start is None:
                self.window_start, self.buffer = ctx.t + 0.1, []   # let motion settle
            if ctx.robot_camera_time is None or ctx.t - ctx.robot_camera_time > cfg.camera_stale_s:
                return None
            self.buffer.extend(o for o in ctx.stone_observations if o.time_s >= self.window_start)
            if ctx.t - self.window_start < cfg.align_window_s:
                return None
            est = self._relative_stone(ctx)
            if est is None or est["count"] < 3:
                self.retry("alignment_measure")
                self.align_iter += 1
                if self.align_iter > cfg.max_align_iterations:
                    self.fail(ctx.t, "perception", "stone not visible during alignment")
                    return None
                self.window_start, self.buffer = None, []
                return None
            sx, sy = est["center"][0], est["center"][1]
            n = est["normal"][:2] / max(np.linalg.norm(est["normal"][:2]), 1e-9)
            p = ctx.estimate.pose
            rel_vis = math.atan2(-n[1], -n[0])           # robot yaw error w.r.t. the measured face normal
            rel_yaw, yaw_source = self._fuse_relative_yaw(ctx, p, rel_vis)
            # The gripper tolerance is on the stone centre in the robot frame, so the
            # lateral error is measured along robot +Y (not along the noisier normal).
            lateral, dist = sy, sx
            record = {"t": ctx.t, "iteration": self.align_iter, "stone_robot": [float(sx), float(sy), float(est["center"][2])],
                      "rel_yaw": rel_yaw, "rel_yaw_vision": rel_vis, "yaw_source": yaw_source, "lateral": lateral, "distance": dist, "count": est["count"],
                      "spread": est["spread_m"], "level": est["level"]}
            self.result["alignment"].append(record)
            self.log("alignment", **record)
            world_c = p.compose(sx, sy)
            wn = (math.cos(p.yaw) * n[0] - math.sin(p.yaw) * n[1], math.sin(p.yaw) * n[0] + math.cos(p.yaw) * n[1])
            self.target["center"] = [world_c[0], world_c[1], float(est["center"][2])]
            self.target["normal"] = list(wn)
            ok = abs(lateral) <= cfg.align_lateral_tol_m and abs(rel_yaw) <= cfg.align_yaw_tol_rad \
                and abs(dist - cfg.align_distance_m) <= cfg.align_distance_tol_m
            if ok:
                lvl = max(1, min(3, est["top_level"]))
                if lvl != self.target.get("level"):
                    self.log("level_update", t=ctx.t, previous=self.target.get("level"), level=lvl)
                self.target["level"] = lvl
                ctx.gripper.issue(f"level{lvl}", ctx.t)
                # Apply the measured residual yaw and put the measured centre exactly on
                # the gripper axis (lateral is measured in the robot frame, so a small
                # rotation here does not feed back into the next measurement).
                self.substep = 2
                self.ctrl.goal = None
                yaw_final = p.yaw + rel_yaw
                self.final_goal = Pose2D(world_c[0] - cfg.grasp_distance_m * math.cos(yaw_final),
                                         world_c[1] - cfg.grasp_distance_m * math.sin(yaw_final), yaw_final)
                self.log("final_approach", t=ctx.t, goal=self.final_goal.as_list())
                return None
            self.align_iter += 1
            self.retry("alignment_iteration")
            if self.align_iter > cfg.max_align_iterations:
                self.fail(ctx.t, "alignment", f"not converged: lateral={lateral*1000:.1f}mm yaw={math.degrees(rel_yaw):.2f}deg")
                return None
            self.substep = 1
            self.ctrl.goal = None
            yaw_goal = p.yaw + rel_yaw
            self.corr_goal = Pose2D(world_c[0] - cfg.align_distance_m * math.cos(yaw_goal),
                                    world_c[1] - cfg.align_distance_m * math.sin(yaw_goal), yaw_goal)
            return None
        if self.substep == 1:      # correct
            cmd, done = self.goto(ctx, self.corr_goal, self.slow)
            if done:
                self.substep, self.window_start, self.buffer = 0, None, []
            return cmd
        if self.substep == 3:      # back off after a failed grasp, then re-measure
            a = ctx.gripper.poll(ctx.t)
            if a is not None and not a.done:
                return None
            goal = self._standoff(self.target["center"], self.target["normal"], cfg.align_distance_m)
            cmd, done = self.goto(ctx, goal, self.slow)
            if done:
                self.substep, self.window_start, self.buffer = 0, None, []
                ctx.gripper.issue(f"level{max(1, min(3, self.target.get('level', 3)))}", ctx.t)
            return cmd
        if self.substep == 2:      # blind final approach on odometry (stone too close for the camera)
            fb = ctx.gripper.robot.gripper_feedback()
            if ctx.gripper.action and not ctx.gripper.action.done:
                ctx.gripper.poll(ctx.t)
                return None
            cmd, done = self.goto(ctx, self.final_goal, self.slow)
            if done:
                self.transition("GRASP", ctx.t, "final approach complete")
            return cmd

    def state_grasp(self, ctx):
        if self.substep == 0:
            ctx.gripper.issue("close", ctx.t, timeout_s=3.0)
            self.grasp_attempts += 1
            self.substep = 1
            return None
        a = ctx.gripper.poll(ctx.t)
        if not a.done:
            return None
        fb = ctx.gripper.robot.gripper_feedback()
        self.log("grasp_result", t=ctx.t, success=a.success, detail=a.detail, holding=fb.holding, attempt=self.grasp_attempts)
        if a.success:
            self.result["grasp_success"] = True
            self.transition("LIFT", ctx.t, "grasp confirmed by actuator feedback")
            return None
        self.retry("grasp")
        if self.grasp_attempts >= self.cfg.max_grasp_attempts:
            ctx.gripper.issue("open", ctx.t)
            self.fail(ctx.t, "grasp", f"failed after {self.grasp_attempts} attempts ({a.detail})")
            return None
        ctx.gripper.issue("open", ctx.t)
        self.align_iter = 0
        self.transition("ALIGNMENT", ctx.t, f"grasp retry ({a.detail})")
        self.substep = 3   # back off first
        return None

    def state_lift(self, ctx):
        if self.substep == 0:
            ctx.gripper.issue("lift", ctx.t, timeout_s=4.0)
            self.substep = 1
            return None
        a = ctx.gripper.poll(ctx.t)
        if not a.done:
            return None
        if not a.success:
            self.fail(ctx.t, "lift", a.detail)
            return None
        self.transition("TRANSPORT", ctx.t, "stone lifted")
        return None

    def state_transport(self, ctx):
        fb = ctx.gripper.robot.gripper_feedback()
        if fb is not None and not fb.holding and self.cfg.grasp_policy == "simulated_holding":
            self.fail(ctx.t, "grasp", "stone lost during transport (holding feedback)")
            return None
        if self.substep == 0:      # back away from the quarry along the approach normal
            goal = self._standoff(self.target["center"], self.target["normal"], self.cfg.backoff_distance_m)
            cmd, done = self.goto(ctx, goal, self.carry)
            if done:
                self.substep, self.window_start, self.buffer = 1, ctx.t + 0.1, []
            return cmd
        if self.substep == 1:      # visual cross-check: the stack top should now be one level lower
            self.buffer.extend(o for o in ctx.stone_observations if o.time_s >= self.window_start)
            if ctx.t - self.window_start < 0.4:
                return None
            est = self._relative_stone(ctx)
            before = self.target.get("level", 0)
            after = est["level"] if est else None
            confirmed = after is not None and after < before
            self.log("grasp_visual_check", t=ctx.t, level_before=before, level_after=after, confirmed=confirmed)
            self.result["grasp_visual_confirmed"] = confirmed
            if self.cfg.grasp_policy == "jaw_and_vision" and not confirmed:
                self.fail(ctx.t, "grasp", "stack top unchanged after lift (vision)")
                return None
            self.substep = 2
            self.ctrl.goal = None
            return None
        z = self.drop_zone
        zone_yaw = math.atan2(z.polygon[0][1] - z.polygon[1][1], z.polygon[0][0] - z.polygon[1][0]) if z.kind == "wall" else 0.0
        # Stone long axis along the wall; robot faces perpendicular, from the throne side (+y).
        yaw = wrap(zone_yaw - math.pi / 2) if math.sin(zone_yaw - math.pi / 2) <= 0 else wrap(zone_yaw + math.pi / 2)
        goal = Pose2D(z.center[0] - math.cos(yaw) * self.cfg.grasp_distance_m,
                      z.center[1] - math.sin(yaw) * self.cfg.grasp_distance_m, yaw)
        cmd, done = self.goto(ctx, goal, self.carry)
        if done:
            self.transition("RELEASE", ctx.t, f"at drop pose for {z.name}")
        return cmd

    def state_release(self, ctx):
        if self.substep == 0:
            ctx.gripper.issue("level1", ctx.t, timeout_s=4.0)
            self.substep = 1
            return None
        a = ctx.gripper.poll(ctx.t)
        if self.substep == 1:
            if not a.done:
                return None
            if not a.success:
                self.log("release_warning", t=ctx.t, detail=a.detail)
            ctx.gripper.issue("open", ctx.t)
            self.substep = 2
            return None
        if not a.done:
            return None
        self.result["release_done"] = True
        p = ctx.estimate.pose
        sx, sy = p.compose(self.cfg.grasp_distance_m, 0.0)
        from .field import stone_footprint
        fp = stone_footprint(sx, sy, p.yaw + math.pi / 2)
        self.result["placement_estimate"] = {"x": sx, "y": sy, "in_zone": self.drop_zone.overlaps(fp),
                                             "fully_in_zone": self.drop_zone.contains(fp)}
        self.log("release", t=ctx.t, **self.result["placement_estimate"])
        self.transition("RETURN", ctx.t, "stone released")
        return None

    def state_return(self, ctx):
        a = ctx.gripper.action
        if a is not None and not a.done:
            ctx.gripper.poll(ctx.t)
        goal = Pose2D(*self.cfg.arrival_pose)
        p = ctx.estimate.pose
        if self.substep == 0:
            # Reverse straight out first if the stone has just been released in front of us.
            cmd, done = self.goto(ctx, goal, self.normal, rotate_first=abs(wrap(goal.yaw - p.yaw)) > 0.3)
            if done:
                fp = robot_footprint(ctx.estimate.pose)
                inside = YELLOW_THRONE_ROOM.contains(fp)
                self.result["returned"] = True
                self.result["arrival_estimate"] = {"inside": inside, "pose": ctx.estimate.pose.as_list()}
                self.transition("SAFE_STOP", ctx.t, f"arrived (estimated fully inside: {inside})")
            return cmd

    def state_safe_stop(self, ctx):
        return BodyCommand()


def _world_obs(o, pose, c):
    from dataclasses import replace
    return replace(o, frame="world", center=np.array([c[0], c[1], o.center[2]]),
                   long_axis_yaw=o.long_axis_yaw + pose.yaw,
                   normal=np.array([math.cos(pose.yaw) * o.normal[0] - math.sin(pose.yaw) * o.normal[1],
                                    math.sin(pose.yaw) * o.normal[0] + math.cos(pose.yaw) * o.normal[1], o.normal[2]]))

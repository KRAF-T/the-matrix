//! Whole-stack match strategy: port of `autonomy/stack_match.StackMatchStrategy`.
//!
//! Python builds it in three layers (`strategy.MatchStrategy` -> `full_match.FullMatchStrategy` ->
//! `stack_match.StackMatchStrategy`). Here it is one type; where a layer overrides a method and calls the one
//! below it, both are kept as separate functions (`base_*`, `full_*`) so the call order is the same:
//!
//! * `goto` (stack: keep the limits) -> `full_goto` (routed legs) -> `base_goto` (pose controller);
//! * `fail` (full: skip the cycle on a job failure) -> `base_fail`;
//! * `state_target_selection` / `state_transport` / `state_release` / `state_return` wrap the full/base versions.
//!
//! Everything is in the team frame: the same code plays both teams.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::f64::consts::PI;

use match_sdk::vision::{group_columns, robust_stone_estimate, Face, StoneObservation};
use match_sdk::GripperCommand;
use serde::Serialize;
use serde_json::{json, Value};

use crate::config::{PlanConfig, StrategyConfig};
use crate::control::{BodyCommand, MotionLimits, PoseController};
use crate::estimator::{Confidence, EstimateSnapshot, StateEstimator};
use crate::field::{
    inside_table, quarries, quarry, robot_footprint, stone_footprint, throne_room, zone, Quarry, GRIPPER_REACH_M,
    STONE_LENGTH, STONE_LEVEL_CENTER_Z, STONE_WIDTH, TABLE_X, TABLE_Y, YELLOW_START_POSE,
};
use crate::geometry::{median, np_arange, remainder, wrap, Pose2D};
use crate::interface::{level_command, GripperSequencer, JAWS_BLOCKED, LIFT_BLOCKED};
use crate::lidar::LidarPerception;
use crate::log::Log;
use crate::navigation::{distance_field, path_length, GridPlanner, Obstacle};

const FULL_STACK: usize = 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    Init,
    Departure,
    TargetSelection,
    Approach,
    Alignment,
    Grasp,
    Lift,
    Transport,
    Release,
    Return,
    SafeStop,
}

impl State {
    pub fn name(self) -> &'static str {
        match self {
            State::Init => "INIT",
            State::Departure => "DEPARTURE",
            State::TargetSelection => "TARGET_SELECTION",
            State::Approach => "APPROACH",
            State::Alignment => "ALIGNMENT",
            State::Grasp => "GRASP",
            State::Lift => "LIFT",
            State::Transport => "TRANSPORT",
            State::Release => "RELEASE",
            State::Return => "RETURN",
            State::SafeStop => "SAFE_STOP",
        }
    }

    fn routed(self) -> bool {
        matches!(self, State::TargetSelection | State::Transport | State::Return)
    }

    fn job_state(self) -> bool {
        matches!(self, State::TargetSelection | State::Approach | State::Alignment | State::Grasp)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum HoldKind {
    Sensor,
    Localization,
    Obstacle,
}

impl HoldKind {
    fn name(self) -> &'static str {
        match self {
            HoldKind::Sensor => "sensor",
            HoldKind::Localization => "localization",
            HoldKind::Obstacle => "obstacle",
        }
    }
}

/// Everything the strategy may read at one tick (no ground truth).
pub struct Context<'a> {
    pub t: f64,
    pub estimate: EstimateSnapshot,
    pub estimator: &'a StateEstimator,
    pub stone_observations: &'a [StoneObservation],
    pub robot_camera_time: Option<f64>,
    pub last_encoder_time: Option<f64>,
    pub last_imu_time: Option<f64>,
    pub lidar: &'a LidarPerception,
    pub gripper: &'a mut GripperSequencer,
    pub camera_obstructed: bool,
}

#[derive(Debug, Clone)]
struct Job {
    cycle: usize,
    quarry: String,
    zone: String,
    drop_level: usize,
    first_of_cycle: bool,
    drop_pose: Pose2D,
}

#[derive(Debug, Clone, Serialize)]
struct Target {
    quarry: String,
    center: [f64; 3],
    level: usize,
    long_axis_yaw: f64,
    normal: [f64; 2],
    observations: usize,
    stack_top_level: Option<usize>,
}

/// Stone estimate relative to the robot (robot_base).
struct RelEstimate {
    center: [f64; 3],
    normal: [f64; 3],
    count: usize,
    spread_m: f64,
    level: usize,
    top_level: usize,
}

struct Route {
    goal: Pose2D,
    pts: Vec<(f64, f64)>,
    i: usize,
    t: f64,
    dynamic: BTreeSet<(i64, i64)>,
}

struct Turn {
    pts: [Pose2D; 2],
    i: usize,
}

#[derive(Debug, Default, Clone, Serialize)]
pub struct StrategyResult {
    pub grasp_success: bool,
    pub release_done: bool,
    pub returned: bool,
    pub failure: Option<Value>,
    pub first_failure: Option<Value>,
    pub transitions: u64,
    pub obstacle_holds: u64,
    pub sensor_holds: u64,
    pub localization_holds: u64,
    pub imu_degraded_events: u64,
    pub retries: BTreeMap<String, u64>,
    pub alignments: u64,
    pub placements: Vec<Value>,
    pub stones_placed: u64,
    pub skipped_cycles: u64,
    pub replans: u64,
    pub jobs: usize,
    pub stacks_placed: u64,
    pub stack_levels_seen: Vec<usize>,
    pub arrival_estimate: Option<Value>,
}

pub struct StackStrategy {
    cfg: StrategyConfig,
    plan: PlanConfig,
    log: Log,
    pub state: State,
    state_since: f64,
    substep: u32,
    ctrl: PoseController,
    pub hold_reason: Option<&'static str>,
    hold_kind: Option<HoldKind>,
    hold_since: f64,
    pub result: StrategyResult,
    target: Option<Target>,
    quarry_index: usize,
    observation_retry: u32,
    align_iter: u32,
    grasp_attempts: i32,
    buffer: Vec<StoneObservation>,
    window_start: Option<f64>,
    imu_degraded: bool,
    blind_since: Option<f64>,
    last_tick: Option<f64>,
    slow: MotionLimits,
    normal: MotionLimits,
    precise: MotionLimits,
    carry: MotionLimits,
    final_goal: Pose2D,
    corr_goal: Pose2D,
    // FullMatchStrategy
    planner: GridPlanner,
    jobs: Vec<Job>,
    job_i: usize,
    job: Option<Job>,
    skips: u32,
    taken: HashMap<String, usize>,
    micro_tries: HashMap<usize, u32>,
    micro_shift: f64,
    micro_goal: Pose2D,
    built: Vec<(f64, f64, f64)>,
    route: Option<Route>,
    pending_open: bool,
    turn_pt: (f64, f64),
    open_t: f64,
    backoff_goal: Pose2D,
    // StackMatchStrategy
    counted_release: Option<usize>,
    turn: Option<Turn>,
    route_tight: bool,
    tick_t: Option<f64>,
    period: Option<f64>,
    rate_logged: bool,
}

fn key_of(tracks: &[(f64, f64, f64)]) -> BTreeSet<(i64, i64)> {
    tracks.iter().map(|&(x, y, _)| ((x * 10.0).round_ties_even() as i64, (y * 10.0).round_ties_even() as i64)).collect()
}

fn seg_dist(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l2 = dx * dx + dy * dy;
    let t = if l2 == 0.0 { 0.0 } else { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0) };
    (p.0 - (a.0 + t * dx)).hypot(p.1 - (a.1 + t * dy))
}

fn world_obs(o: &StoneObservation, pose: &Pose2D, c: (f64, f64)) -> StoneObservation {
    let (s, co) = pose.yaw.sin_cos();
    let mut w = o.clone();
    w.frame = "world".into();
    w.center = [c.0, c.1, o.center[2]];
    w.long_axis_yaw = o.long_axis_yaw + pose.yaw;
    w.normal = [co * o.normal[0] - s * o.normal[1], s * o.normal[0] + co * o.normal[1], o.normal[2]];
    w
}

impl StackStrategy {
    pub fn new(cfg: StrategyConfig, plan: PlanConfig, log: Log) -> Self {
        // MatchStrategy
        let slow = MotionLimits {
            max_speed: 0.06,
            max_turn: 0.3,
            accel: 0.3,
            pos_tolerance: 0.0015,
            yaw_tolerance: 0.006,
            min_speed: 0.008,
            min_turn: 0.03,
            settle_s: 0.25,
            k_pos: 1.5,
            k_yaw: 2.0,
            ..MotionLimits::default()
        };
        let precise = MotionLimits { max_speed: 0.15, max_turn: 1.0, accel: 0.4, pos_tolerance: 0.004, yaw_tolerance: 0.01, settle_s: 0.2, ..MotionLimits::default() };
        let carry = MotionLimits { max_speed: 0.18, max_turn: 0.6, accel: 0.3, pos_tolerance: 0.006, yaw_tolerance: 0.01, settle_s: 0.2, ..MotionLimits::default() };
        // FullMatchStrategy, then StackMatchStrategy
        let carry = MotionLimits { max_speed: plan.carry_speed_m_s, max_turn: plan.carry_turn_rad_s, ..carry };
        let normal = MotionLimits {
            max_speed: plan.travel_speed_m_s,
            accel: plan.travel_accel_m_s2,
            max_turn: plan.travel_turn_rad_s,
            turn_accel: plan.travel_turn_accel_rad_s2,
            k_pos: plan.travel_k_pos,
            ..MotionLimits::default()
        };
        let carry = MotionLimits { max_speed: plan.carry_speed_m_s, accel: plan.carry_accel_m_s2, max_turn: plan.carry_turn_rad_s, k_pos: plan.carry_k_pos, ..carry };
        let mut s = Self {
            cfg,
            plan,
            log,
            state: State::Init,
            state_since: 0.0,
            substep: 0,
            ctrl: PoseController::new(MotionLimits::default()),
            hold_reason: None,
            hold_kind: None,
            hold_since: 0.0,
            result: StrategyResult::default(),
            target: None,
            quarry_index: 0,
            observation_retry: 0,
            align_iter: 0,
            grasp_attempts: 0,
            buffer: Vec::new(),
            window_start: None,
            imu_degraded: false,
            blind_since: None,
            last_tick: None,
            slow,
            normal,
            precise,
            carry,
            final_goal: Pose2D::new(0.0, 0.0, 0.0),
            corr_goal: Pose2D::new(0.0, 0.0, 0.0),
            planner: GridPlanner::new(0.02),
            jobs: Vec::new(),
            job_i: 0,
            job: None,
            skips: 0,
            taken: HashMap::new(),
            micro_tries: HashMap::new(),
            micro_shift: 0.0,
            micro_goal: Pose2D::new(0.0, 0.0, 0.0),
            built: Vec::new(),
            route: None,
            pending_open: false,
            turn_pt: (0.0, 0.0),
            open_t: 0.0,
            backoff_goal: Pose2D::new(0.0, 0.0, 0.0),
            counted_release: None,
            turn: None,
            route_tight: false,
            tick_t: None,
            period: None,
            rate_logged: false,
        };
        // One job (the whole stack) per cycle.
        s.jobs = s
            .plan
            .cycles
            .iter()
            .enumerate()
            .map(|(ci, c)| Job { cycle: ci, quarry: c.quarry.clone(), zone: c.zone.clone(), drop_level: 1, first_of_cycle: true, drop_pose: s.drop_pose(&c.quarry, &c.zone) })
            .collect();
        s.result.jobs = s.jobs.len();
        s.start_job();
        s
    }

    /// The plan as JSON (jobs, pick and drop poses, routes from the start), to check the port offline.
    pub fn describe_plan(&mut self) -> Value {
        let start = YELLOW_START_POSE;
        let jobs: Vec<Value> = self
            .jobs
            .clone()
            .iter()
            .map(|j| {
                let pick = self.pick_pose(&j.quarry);
                let obstacles = self.static_obstacles();
                let route = self.planner.plan((start.x, start.y), (j.drop_pose.x, j.drop_pose.y), &obstacles, self.plan.robot_radius_m, self.plan.border_margin_m, self.plan.route_clear_radius_m);
                json!({"quarry": j.quarry, "zone": j.zone, "approach_yaw": self.approach_yaw(quarry(&j.quarry)),
                       "pick": pick.as_list(), "drop": j.drop_pose.as_list(), "route_start_to_drop": route,
                       "turning_point_at_drop": self.turning_point(&j.drop_pose)})
            })
            .collect();
        let obstacles = self.static_obstacles();
        let pts = [(0.5, -0.5), (-0.5, 0.3), (0.6, 0.9), (-0.6, -0.9), (0.0, 0.0), (0.3, -1.1), (-0.3, 1.1)];
        let probes: Vec<Value> = pts
            .iter()
            .flat_map(|&a| pts.iter().map(move |&b| (a, b)))
            .filter(|(a, b)| a != b)
            .map(|(a, b)| json!(self.planner.plan(a, b, &obstacles, 0.28, 0.17, 0.10)))
            .collect();
        json!({"probes": probes, "quarries": quarries().iter().map(|q| json!({"name": q.name, "center": [q.center.0, q.center.1], "yaw": q.long_axis_yaw})).collect::<Vec<_>>(), "jobs": jobs})
    }

    // -- bookkeeping -------------------------------------------------------------------------------------------------
    fn transition(&mut self, new: State, t: f64, reason: &str) {
        self.log.event("transition", json!({"t": t, "previous": self.state.name(), "state": new.name(), "reason": reason}));
        eprintln!("[stack_match] t={t:6.2} {} -> {} ({reason})", self.state.name(), new.name());
        self.state = new;
        self.state_since = t;
        self.substep = 0;
        self.buffer.clear();
        self.window_start = None;
        self.ctrl.reset();
        self.result.transitions += 1;
    }

    fn base_fail(&mut self, t: f64, kind: &str, detail: &str, next: State) {
        let failure = json!({"t": t, "state": self.state.name(), "kind": kind, "detail": detail});
        self.log.event("failure", failure.clone());
        if self.result.first_failure.is_none() {
            self.result.first_failure = Some(failure.clone());
        }
        self.result.failure = Some(failure);
        self.transition(next, t, &format!("{kind}: {detail}"));
    }

    /// A job failure skips to the next cycle while there is time for it; anything else goes to `base_fail`.
    fn fail(&mut self, t: f64, kind: &str, detail: &str, next: State) {
        if self.state.job_state()
            && next == State::Return
            && ["perception", "alignment", "grasp", "timeout"].contains(&kind)
            && self.skips < self.plan.max_job_skips
        {
            let cycle = self.job.as_ref().map_or(usize::MAX, |j| j.cycle);
            let nxt = if cycle == usize::MAX { None } else { self.jobs.iter().position(|j| j.cycle > cycle) };
            if let Some(n) = nxt {
                let j = &self.jobs[n];
                if t + self.job_estimate(j) + self.return_estimate(&j.drop_pose) <= self.plan.start_deadline_s {
                    let failure = json!({"t": t, "state": self.state.name(), "kind": kind, "detail": detail});
                    self.log.event("failure", failure.clone());
                    if self.result.first_failure.is_none() {
                        self.result.first_failure = Some(failure);
                    }
                    self.skips += 1;
                    self.result.skipped_cycles += 1;
                    self.log.event("cycle_skipped", json!({"t": t, "cycle": cycle, "next_job": n, "reason": format!("{kind}: {detail}")}));
                    self.job_i = n;
                    self.start_job();
                    self.pending_open = true;
                    self.transition(State::TargetSelection, t, &format!("cycle skipped ({kind})"));
                    return;
                }
            }
        }
        self.base_fail(t, kind, detail, next);
    }

    fn retry(&mut self, key: &str) {
        *self.result.retries.entry(key.into()).or_insert(0) += 1;
    }

    fn elapsed(&self, t: f64) -> f64 {
        t - self.state_since
    }

    // -- motion ------------------------------------------------------------------------------------------------------
    fn base_goto(&mut self, ctx: &Context, goal: Pose2D, limits: MotionLimits, rotate_first: bool) -> (BodyCommand, bool) {
        if self.ctrl.goal != Some(goal) {
            self.ctrl.set_goal(goal, rotate_first, limits);
        }
        self.ctrl.step(&ctx.estimate.pose, ctx.t, Some(ctx.estimate.time_s))
    }

    fn full_goto(&mut self, ctx: &Context, goal: Pose2D, limits: MotionLimits, rotate_first: bool) -> (BodyCommand, bool) {
        let p = ctx.estimate.pose;
        if self.state.routed() && (goal.x - p.x).hypot(goal.y - p.y) > 0.35 {
            return self.route_step(ctx, goal, limits);
        }
        self.route = None;
        self.base_goto(ctx, goal, limits, rotate_first)
    }

    fn goto(&mut self, ctx: &Context, goal: Pose2D, limits: MotionLimits) -> (BodyCommand, bool) {
        let limits = self.rate_limited(limits);
        let out = self.full_goto(ctx, goal, limits, false);
        if self.ctrl.goal == Some(goal) {
            self.ctrl.limits = limits; // the controller only takes new limits with a new goal
        }
        out
    }

    /// Control-rate adaptation (off by default, `plan.rate_adaptation`).
    fn rate_limited(&mut self, limits: MotionLimits) -> MotionLimits {
        let Some(period) = self.period else { return limits };
        if !self.plan.rate_adaptation || period <= self.plan.reference_period_s {
            return limits;
        }
        let s = self.plan.reference_period_s / period;
        let out = MotionLimits {
            k_pos: limits.k_pos.min(self.plan.gain_period_product / period),
            k_yaw: limits.k_yaw.min(self.plan.gain_period_product / period),
            max_speed: limits.max_speed.min(0.35f64.max(self.plan.travel_speed_m_s * s)),
            accel: limits.accel.min(0.5f64.max(self.plan.travel_accel_m_s2 * s)),
            max_turn: limits.max_turn.min(1.2f64.max(self.plan.travel_turn_rad_s * s)),
            min_speed: limits.min_speed.min(0.5 * limits.pos_tolerance / period),
            min_turn: limits.min_turn.min(0.5 * limits.yaw_tolerance / period),
            ..limits
        };
        if !self.rate_logged && out != limits {
            self.rate_logged = true;
            self.log.event("rate_adapted", json!({"period": period, "k_pos": out.k_pos, "max_speed": out.max_speed, "accel": out.accel}));
        }
        out
    }

    // -- routing ---------------------------------------------------------------------------------------------------
    fn static_obstacles(&self) -> Vec<Obstacle> {
        let mut obs: Vec<Obstacle> = quarries()
            .iter()
            .filter(|q| self.taken.get(&q.name).copied().unwrap_or(0) < 3)
            .map(|q| Obstacle::Rect { cx: q.center.0, cy: q.center.1, length: STONE_LENGTH, width: STONE_WIDTH, yaw: q.long_axis_yaw })
            .collect();
        obs.extend(self.built.iter().map(|&(x, y, yaw)| Obstacle::Rect { cx: x, cy: y, length: STONE_LENGTH, width: STONE_WIDTH, yaw }));
        obs
    }

    /// Confirmed LiDAR tracks near a path: (x, y, radius).
    fn tracks_near(&self, ctx: &Context, pts: &[(f64, f64)], start: (f64, f64)) -> Vec<(f64, f64, f64)> {
        let reach = 0.5;
        let mut poly = vec![start];
        poly.extend_from_slice(pts);
        ctx.lidar
            .confirmed()
            .into_iter()
            .filter(|tr| {
                let dmin = if poly.len() > 1 {
                    (0..poly.len() - 1).map(|i| seg_dist((tr.x, tr.y), poly[i], poly[i + 1])).fold(f64::INFINITY, f64::min)
                } else {
                    9.0
                };
                dmin < tr.radius + self.plan.track_clearance_m + reach
            })
            .map(|tr| (tr.x, tr.y, tr.radius))
            .collect()
    }

    /// Never cut through a wall: full inflation first, then narrower passages (driven slowly).
    fn plan_route(&mut self, ctx: &Context, goal: Pose2D, tracks: &[(f64, f64, f64)]) -> Vec<(f64, f64)> {
        let p = ctx.estimate.pose;
        let mut obstacles = self.static_obstacles();
        obstacles.extend(tracks.iter().map(|&(x, y, r)| Obstacle::Disc { cx: x, cy: y, r: r + self.plan.track_clearance_m }));
        for radius in [self.plan.robot_radius_m, 0.24, 0.215] {
            if let Some(pts) =
                self.planner.plan((p.x, p.y), (goal.x, goal.y), &obstacles, radius, self.plan.border_margin_m, self.plan.route_clear_radius_m)
            {
                self.route_tight = radius < self.plan.robot_radius_m;
                if self.route_tight {
                    self.log.event("route_tight", json!({"t": ctx.t, "radius": radius, "goal": goal.as_list()}));
                }
                return pts;
            }
        }
        self.route_tight = true;
        self.log.event("route_failed", json!({"t": ctx.t, "start": [p.x, p.y], "goal": goal.as_list()}));
        vec![(goal.x, goal.y)]
    }

    fn route_step(&mut self, ctx: &Context, goal: Pose2D, mut limits: MotionLimits) -> (BodyCommand, bool) {
        if self.route_tight {
            limits.max_speed = limits.max_speed.min(self.plan.tight_speed_m_s);
        }
        let p = ctx.estimate.pose;
        if let Some(r) = &self.route {
            if r.goal == goal && ctx.t - r.t > self.plan.replan_period_s {
                let near = self.tracks_near(ctx, &r.pts[r.i..], (p.x, p.y));
                if key_of(&near) != r.dynamic {
                    self.log.event("replan", json!({"t": ctx.t, "reason": if near.is_empty() { "clear" } else { "track" }, "tracks": near}));
                    self.result.replans += 1;
                    self.route = None;
                }
            }
        }
        if self.route.as_ref().is_none_or(|r| r.goal != goal) {
            let near = self.tracks_near(ctx, &[(goal.x, goal.y)], (p.x, p.y));
            let pts = self.plan_route(ctx, goal, &near);
            self.log.event(
                "route",
                json!({"t": ctx.t, "state": self.state.name(), "start": [p.x, p.y], "goal": goal.as_list(), "waypoints": pts,
                       "length": path_length((p.x, p.y), &pts)}),
            );
            self.route = Some(Route { goal, pts, i: 0, t: ctx.t, dynamic: key_of(&near) });
        }
        loop {
            let r = self.route.as_ref().expect("route planned");
            let last = r.i + 1 >= r.pts.len();
            let wp = if last { goal } else { Pose2D::new(r.pts[r.i].0, r.pts[r.i].1, goal.yaw) };
            let lim = if last { limits } else { MotionLimits { pos_tolerance: 0.07, settle_s: 0.0, yaw_tolerance: 10.0, ..limits } };
            let (cmd, done) = self.base_goto(ctx, wp, lim, false);
            if done && !last {
                self.route.as_mut().expect("route").i += 1;
                continue;
            }
            return (cmd, done);
        }
    }

    // -- turning safely --------------------------------------------------------------------------------------------
    // The open jaws (and a carried stack) sweep ~0.37 m around the robot centre: every large heading change is done
    // on the spot, at a point with that much free space, reached by sliding with the heading unchanged.
    fn clearance(&self, x: f64, y: f64) -> f64 {
        let obs = self.static_obstacles();
        let d = if obs.is_empty() { 9.0 } else { distance_field(x, y, &obs) };
        let border = (x - TABLE_X.0).min(TABLE_X.1 - x).min(y - TABLE_Y.0).min(TABLE_Y.1 - y);
        d.min(border)
    }

    fn turning_point(&self, pose: &Pose2D) -> (f64, f64) {
        let need = self.plan.turn_clearance_m;
        if self.clearance(pose.x, pose.y) >= need {
            return (pose.x, pose.y);
        }
        let (hx, hy) = (pose.yaw.cos(), pose.yaw.sin());
        let mut best: Option<(f64, f64, f64)> = None;
        for r in np_arange(0.05, self.plan.turn_search_m + 1e-9, 0.05) {
            for k in 0..24 {
                let a = 2.0 * PI * k as f64 / 24.0;
                let (mx, my) = (r * a.cos(), r * a.sin());
                if mx * hx + my * hy > 0.2 * r {
                    continue; // never slide towards the jaws
                }
                let (x, y) = (pose.x + mx, pose.y + my);
                let c = self.clearance(x, y);
                let path_ok = [0.25, 0.5, 0.75].iter().all(|f| self.clearance(pose.x + f * mx, pose.y + f * my) >= 0.16);
                if c >= need && path_ok {
                    return (x, y);
                }
                if path_ok && best.is_none_or(|b| c > b.0) {
                    best = Some((c, x, y));
                }
            }
            if best.is_some() && r >= self.plan.turn_search_m - 1e-9 {
                break;
            }
        }
        best.map_or((pose.x, pose.y), |b| (b.1, b.2))
    }

    fn plan_turn(&mut self, ctx: &Context, yaw: f64, reason: &str) {
        let p = ctx.estimate.pose;
        if wrap(yaw - p.yaw).abs() < 0.15 {
            self.turn = None;
            return;
        }
        let (x, y) = self.turning_point(&p);
        self.turn = Some(Turn { pts: [Pose2D::new(x, y, p.yaw), Pose2D::new(x, y, wrap(yaw))], i: 0 });
        self.ctrl.goal = None;
        self.log.event(
            "safe_turn",
            json!({"t": ctx.t, "reason": reason, "at": [x, y], "from_yaw": p.yaw, "to_yaw": wrap(yaw), "clearance": self.clearance(x, y)}),
        );
    }

    /// (command, done); `None` command once the turn is over.
    fn turn_step(&mut self, ctx: &Context, limits: MotionLimits) -> (BodyCommand, bool) {
        let Some(tr) = &self.turn else { return (BodyCommand::ZERO, true) };
        let goal = tr.pts[tr.i];
        let lim = MotionLimits {
            pos_tolerance: limits.pos_tolerance.max(0.015),
            yaw_tolerance: limits.yaw_tolerance.max(0.03),
            settle_s: 0.0,
            ..limits
        };
        let (cmd, done) = self.full_goto(ctx, goal, lim, false);
        if done {
            let tr = self.turn.as_mut().expect("turn");
            tr.i += 1;
            self.ctrl.goal = None;
            if tr.i >= tr.pts.len() {
                self.turn = None;
                return (BodyCommand::ZERO, true);
            }
        }
        (cmd, false)
    }

    // -- plan geometry ---------------------------------------------------------------------------------------------
    /// Robot yaw facing the stack from the side inside the table and nearest the throne.
    fn approach_yaw(&self, q: &Quarry) -> f64 {
        let n_yaw = q.long_axis_yaw + PI / 2.0;
        let mut best: Option<(f64, f64)> = None;
        for cand in [n_yaw, n_yaw + PI] {
            let sx = q.center.0 + cand.cos() * self.cfg.observe_distance_m;
            let sy = q.center.1 + cand.sin() * self.cfg.observe_distance_m;
            if sx.abs() > 0.85 || sy.abs() > 1.35 {
                continue;
            }
            let d = (sx - YELLOW_START_POSE.x).hypot(sy - YELLOW_START_POSE.y);
            if best.is_none_or(|b| d < b.0) {
                best = Some((d, cand));
            }
        }
        wrap(best.map_or(n_yaw, |b| b.1) + PI)
    }

    fn pick_pose(&self, qname: &str) -> Pose2D {
        let q = quarry(qname);
        let yaw = self.approach_yaw(q);
        Pose2D::new(q.center.0 - yaw.cos() * GRIPPER_REACH_M, q.center.1 - yaw.sin() * GRIPPER_REACH_M, yaw)
    }

    /// Both sides of the zone; keep only those the robot can back away from.
    fn drop_pose(&self, qname: &str, zname: &str) -> Pose2D {
        let z = zone(zname);
        let reference = self.pick_pose(qname);
        let (m, b) = (self.plan.pose_margin_m, self.plan.release_backoff_m);
        let mut best: Option<(f64, Pose2D)> = None;
        for facing in [z.axis_yaw() + PI / 2.0, z.axis_yaw() - PI / 2.0] {
            let pose = Pose2D::new(z.center.0 - facing.cos() * GRIPPER_REACH_M, z.center.1 - facing.sin() * GRIPPER_REACH_M, wrap(facing));
            let back = (pose.x - facing.cos() * b, pose.y - facing.sin() * b);
            let inside = [(pose.x, pose.y), back].iter().all(|&(px, py)| inside_table(px, py, m));
            let d = (pose.x - reference.x).hypot(pose.y - reference.y) + if inside { 0.0 } else { 100.0 };
            if best.is_none_or(|bst| d < bst.0) {
                best = Some((d, pose));
            }
        }
        best.expect("two candidates").1
    }

    fn standoff(center: [f64; 3], normal: [f64; 2], distance: f64) -> Pose2D {
        let yaw = (-normal[1]).atan2(-normal[0]);
        Pose2D::new(center[0] + normal[0] * distance, center[1] + normal[1] * distance, yaw)
    }

    fn start_job(&mut self) {
        self.job = self.jobs.get(self.job_i).cloned();
        let Some(job) = &self.job else { return };
        self.cfg.quarries = vec![job.quarry.clone()];
        self.quarry_index = 0;
        self.observation_retry = 0;
        self.align_iter = 0;
        self.grasp_attempts = 0;
        self.target = None;
        self.blind_since = None;
        self.route = None;
    }

    // -- time guard ------------------------------------------------------------------------------------------------
    fn return_estimate(&self, pose: &Pose2D) -> f64 {
        let a = self.cfg.arrival_pose;
        let d = (a.0 - pose.x).hypot(a.1 - pose.y) * 1.35;
        d / self.plan.return_speed_m_s + self.plan.return_fixed_s
    }

    fn job_estimate(&self, job: &Job) -> f64 {
        self.plan.stone_cycle_s + if job.first_of_cycle { self.plan.first_stone_extra_s } else { 0.0 }
    }

    fn can_start(&self, t: f64, job: &Job) -> bool {
        let end = t + self.job_estimate(job);
        let ok = end + self.return_estimate(&job.drop_pose) <= self.plan.start_deadline_s;
        self.log.event("time_guard", json!({"t": t, "job": self.job_i, "projected_drop": end, "ok": ok}));
        ok
    }

    fn next_heading(&self, t: f64) -> f64 {
        let j = self.job_i + 1;
        if j < self.jobs.len() && self.can_start(t, &self.jobs[j]) {
            return self.approach_yaw(quarry(&self.jobs[j].quarry));
        }
        self.cfg.arrival_pose.2
    }

    fn next_job(&mut self, t: f64) {
        self.job_i += 1;
        if self.job_i >= self.jobs.len() {
            self.job = None;
            self.transition(State::Return, t, "plan complete");
            return;
        }
        let nxt = self.jobs[self.job_i].clone();
        if !self.can_start(t, &nxt) {
            self.job = None;
            self.transition(State::Return, t, "no time for another stone");
            return;
        }
        self.start_job();
        self.transition(State::TargetSelection, t, &format!("next stone: {} -> {} level {}", nxt.quarry, nxt.zone, nxt.drop_level));
    }

    // -- supervisor ------------------------------------------------------------------------------------------------
    fn supervise(&mut self, ctx: &Context, proposed: BodyCommand) -> BodyCommand {
        if let Some(last) = self.tick_t {
            let dt = ctx.t - last;
            if 0.0 < dt && dt < 0.5 {
                self.period = Some(self.period.map_or(dt, |p| 0.9 * p + 0.1 * dt));
            }
        }
        self.tick_t = Some(ctx.t);
        let t = ctx.t;
        if self.state == State::SafeStop {
            return BodyCommand::ZERO;
        }
        if t >= self.cfg.final_stop_time_s {
            self.transition(State::SafeStop, t, "match end guard");
            return BodyCommand::ZERO;
        }
        if t >= self.cfg.return_time_s && !matches!(self.state, State::Return | State::Release | State::SafeStop | State::Init) {
            self.fail(t, "time", "return deadline reached before task completion", State::Return);
            return BodyCommand::ZERO;
        }
        let enc_age = ctx.last_encoder_time.map(|e| t - e);
        let imu_age = ctx.last_imu_time.map(|i| t - i);
        if self.state != State::Init && enc_age.is_none_or(|a| a > self.cfg.encoder_stale_s) {
            // Without wheel odometry there is no translation estimate: hold, then stop.
            let detail = format!("encoders stale ({enc_age:?})");
            return self.hold(t, HoldKind::Sensor, &detail, self.cfg.stale_abort_s, State::SafeStop);
        }
        // A late IMU only degrades heading: motion continues at reduced speed.
        let imu_degraded = self.state != State::Init && imu_age.is_none_or(|a| a > self.cfg.imu_stale_s);
        if imu_degraded != self.imu_degraded {
            self.log.event(if imu_degraded { "imu_degraded" } else { "imu_recovered" }, json!({"t": t, "age": imu_age, "state": self.state.name()}));
            self.imu_degraded = imu_degraded;
            if imu_degraded {
                self.result.imu_degraded_events += 1;
            }
        }
        if ctx.estimate.confidence == Confidence::Lost && self.state != State::Init {
            let detail = format!("sigma_xy={:.3} sigma_yaw={:.3}", ctx.estimate.sigma_xy, ctx.estimate.sigma_yaw);
            return self.hold(t, HoldKind::Localization, &detail, self.cfg.localization_wait_s, State::SafeStop);
        }
        if !proposed.is_zero() {
            let hits = ctx.lidar.blocking(&ctx.estimate.pose, proposed.vx, proposed.vy, proposed.wz);
            if let Some((tr, lx, ly)) = hits.first() {
                let detail = format!("track {} at robot ({lx:.2},{ly:.2})", tr.track_id);
                let abort = if self.state != State::Return { State::Return } else { State::SafeStop };
                return self.hold(t, HoldKind::Obstacle, &detail, self.cfg.obstacle_abort_s, abort);
            }
        }
        if let Some(kind) = self.hold_kind.take() {
            self.log.event("hold_end", json!({"t": t, "kind": kind.name(), "duration": t - self.hold_since}));
            self.hold_reason = None;
            self.ctrl.reset();
        }
        if ctx.estimate.confidence == Confidence::Degraded || self.imu_degraded {
            return BodyCommand { vx: proposed.vx * 0.6, vy: proposed.vy * 0.6, wz: proposed.wz * 0.7 };
        }
        proposed
    }

    fn hold(&mut self, t: f64, kind: HoldKind, detail: &str, abort_after: f64, abort_state: State) -> BodyCommand {
        if self.hold_kind != Some(kind) {
            self.hold_kind = Some(kind);
            self.hold_reason = Some(kind.name());
            self.hold_since = t;
            match kind {
                HoldKind::Sensor => self.result.sensor_holds += 1,
                HoldKind::Localization => self.result.localization_holds += 1,
                HoldKind::Obstacle => self.result.obstacle_holds += 1,
            }
            self.log.event("hold_start", json!({"t": t, "kind": kind.name(), "detail": detail, "state": self.state.name()}));
        }
        // Freeze the state's own timeout while holding.
        if let Some(last) = self.last_tick {
            self.state_since += (t - last).max(0.0);
        }
        if t - self.hold_since > abort_after {
            self.hold_kind = None;
            self.hold_reason = None;
            self.fail(t, kind.name(), &format!("held {abort_after:.1}s: {detail}"), abort_state);
        }
        self.ctrl.reset();
        BodyCommand::ZERO
    }

    // -- main step -------------------------------------------------------------------------------------------------
    pub fn step(&mut self, ctx: &mut Context) -> BodyCommand {
        let t = ctx.t;
        if self.pending_open {
            ctx.gripper.issue(GripperCommand::Open, t, 4.0);
            self.pending_open = false;
        }
        if self.last_tick.is_none() {
            self.last_tick = Some(t);
        }
        if let Some(&timeout) = self.cfg.timeouts.get(self.state.name()) {
            if self.hold_kind.is_none() && self.elapsed(t) > timeout {
                let nxt = if self.state == State::Return { State::SafeStop } else { State::Return };
                let detail = format!("{} exceeded {timeout:.1}s", self.state.name());
                self.fail(t, "timeout", &detail, nxt);
            }
        }
        let proposed = match self.state {
            State::Init => self.state_init(ctx),
            State::Departure => self.state_departure(ctx),
            State::TargetSelection => self.state_target_selection(ctx),
            State::Approach => self.state_approach(ctx),
            State::Alignment => self.state_alignment(ctx),
            State::Grasp => self.state_grasp(ctx),
            State::Lift => self.state_lift(ctx),
            State::Transport => self.state_transport(ctx),
            State::Release => self.state_release(ctx),
            State::Return => self.state_return(ctx),
            State::SafeStop => BodyCommand::ZERO,
        };
        let cmd = self.supervise(ctx, proposed);
        self.last_tick = Some(t);
        cmd
    }

    // -- states ------------------------------------------------------------------------------------------------------
    fn state_init(&mut self, ctx: &mut Context) -> BodyCommand {
        // Wait for fresh odometry/IMU, estimate gyro bias while stationary, prepare gripper.
        if self.substep == 0 {
            ctx.gripper.issue(GripperCommand::Open, ctx.t, 4.0);
            self.substep = 1;
        }
        if ctx.last_encoder_time.is_none() || ctx.last_imu_time.is_none() {
            return BodyCommand::ZERO;
        }
        if self.elapsed(ctx.t) >= self.cfg.gyro_bias_window_s {
            self.transition(State::Departure, ctx.t, "sensors fresh, gyro bias estimated");
        }
        BodyCommand::ZERO
    }

    fn state_departure(&mut self, ctx: &mut Context) -> BodyCommand {
        let s = YELLOW_START_POSE;
        let b = self.cfg.departure_backoff_m;
        let back = Pose2D::new(s.x - s.yaw.cos() * b, s.y - s.yaw.sin() * b, s.yaw);
        let lim = MotionLimits { pos_tolerance: 0.03, yaw_tolerance: 0.4, settle_s: 0.0, ..self.normal };
        let (cmd, done) = self.base_goto(ctx, back, lim, false);
        if done {
            self.transition(State::TargetSelection, ctx.t, "backed out of the throne room");
        }
        cmd
    }

    fn state_target_selection(&mut self, ctx: &mut Context) -> BodyCommand {
        let cmd = self.base_target_selection(ctx);
        if self.state == State::Approach && self.target.as_ref().is_some_and(|tg| tg.level != 1) {
            // Grip the bottom stone: the stones above ride along.
            let tg = self.target.as_mut().expect("target");
            let seen = tg.level;
            self.result.stack_levels_seen.push(seen);
            tg.stack_top_level = Some(seen);
            tg.level = 1;
            tg.center[2] = STONE_LEVEL_CENTER_Z[0];
            self.log.event("stack_target", json!({"t": ctx.t, "quarry": tg.quarry, "top_level": seen}));
            ctx.gripper.issue(GripperCommand::Level1, ctx.t, 4.0);
        }
        cmd
    }

    fn base_target_selection(&mut self, ctx: &mut Context) -> BodyCommand {
        let t = ctx.t;
        let q = quarry(&self.cfg.quarries[self.quarry_index]);
        let yaw = self.approach_yaw(q);
        let lateral = [0.0, 0.10, -0.10][(self.observation_retry as usize).min(2)];
        let n = (-yaw.cos(), -yaw.sin());
        let side = (-n.1, n.0);
        let d = self.cfg.observe_distance_m;
        let goal = Pose2D::new(q.center.0 + n.0 * d + side.0 * lateral, q.center.1 + n.1 * d + side.1 * lateral, yaw);
        if self.substep == 0 {
            let (cmd, done) = self.goto(ctx, goal, self.normal);
            if done {
                self.substep = 1;
                self.window_start = Some(t);
                self.buffer.clear();
                ctx.gripper.issue(GripperCommand::Level3, t, 4.0);
            }
            return cmd;
        }
        // Observe while stationary.
        if ctx.robot_camera_time.is_none_or(|rt| t - rt > self.cfg.camera_stale_s) {
            return BodyCommand::ZERO; // camera stale: wait (state timeout bounds this)
        }
        let ws = self.window_start.expect("window started");
        self.buffer.extend(ctx.stone_observations.iter().filter(|o| o.time_s >= ws).cloned());
        if t - ws < self.cfg.observe_window_s {
            return BodyCommand::ZERO;
        }
        let world: Vec<StoneObservation> = self
            .buffer
            .iter()
            .map(|o| {
                let p = ctx.estimator.pose_at(o.time_s).expect("estimator history");
                world_obs(o, &p, p.compose(o.center[0], o.center[1]))
            })
            .collect();
        let mut cols: Vec<_> = group_columns(&world, 0.07)
            .into_iter()
            .filter(|c| (c.center_xy[0] - q.center.0).hypot(c.center_xy[1] - q.center.1) < self.cfg.quarry_gate_m)
            .collect();
        self.log.event(
            "selection",
            json!({"t": t, "quarry": q.name, "observations": self.buffer.len(),
                   "columns": cols.iter().map(|c| json!({"x": c.center_xy[0], "y": c.center_xy[1], "top_level": c.top_level(), "n": c.observations.len()})).collect::<Vec<_>>()}),
        );
        cols.sort_by_key(|c| std::cmp::Reverse(c.top_level()));
        let mut best = None;
        for c in &cols {
            // Only the highest level seen in the column is accessible.
            let top: Vec<StoneObservation> = c.top().into_iter().cloned().collect();
            if let Some(est) = robust_stone_estimate(&top) {
                if est.count >= 3 && est.spread_m < 0.03 && est.level == c.top_level() {
                    best = Some(est);
                    break;
                }
            }
        }
        if best.is_none() && t - ws < 3.0 * self.cfg.observe_window_s {
            return BodyCommand::ZERO; // keep observing a little longer before retrying elsewhere
        }
        if best.is_none() && cols.is_empty() && ctx.camera_obstructed {
            // Nothing where the quarry should be and the view is obstructed: wait for it to clear (bounded).
            let since = *self.blind_since.get_or_insert_with(|| {
                self.log.event("camera_blind", json!({"t": t, "quarry": q.name}));
                t
            });
            if t - since < self.cfg.blind_wait_s {
                self.state_since = t;
                self.window_start = Some(t);
                self.buffer.clear();
                return BodyCommand::ZERO;
            }
        }
        if let Some(since) = self.blind_since.take() {
            self.log.event("camera_blind_end", json!({"t": t, "duration": t - since, "observations": self.buffer.len()}));
        }
        let Some(est) = best else {
            self.observation_retry += 1;
            self.retry("observation");
            self.state_since = t; // each bounded re-observation gets its own budget
            if self.observation_retry > self.cfg.max_observation_retries {
                self.quarry_index += 1;
                self.observation_retry = 0;
                if self.quarry_index >= self.cfg.quarries.len() {
                    self.fail(t, "perception", "no accessible stone found", State::Return);
                    return BodyCommand::ZERO;
                }
            }
            self.substep = 0;
            self.ctrl.goal = None;
            return BodyCommand::ZERO;
        };
        let nn = est.normal[0].hypot(est.normal[1]).max(1e-9);
        let target = Target {
            quarry: q.name.clone(),
            center: est.center,
            level: est.level,
            long_axis_yaw: est.long_axis_yaw,
            normal: [est.normal[0] / nn, est.normal[1] / nn],
            observations: est.count,
            stack_top_level: None,
        };
        self.log.event("target", json!({"t": t, "target": target}));
        self.target = Some(target);
        let lvl = est.level.clamp(1, 3);
        ctx.gripper.issue(level_command(lvl), t, 4.0);
        self.transition(State::Approach, t, &format!("top stone level {lvl} at ({:.3},{:.3})", est.center[0], est.center[1]));
        BodyCommand::ZERO
    }

    /// From the drop pose, the raised jaws sweep 0.34 m around the base: slide (heading kept) to a turning point
    /// between the wall and the quarry, turn there, then slide in to the alignment standoff.
    fn state_approach(&mut self, ctx: &mut Context) -> BodyCommand {
        let tg = self.target.clone().expect("target");
        let goal = Self::standoff(tg.center, tg.normal, self.cfg.align_distance_m);
        let p = ctx.estimate.pose;
        if self.substep == 0 {
            if remainder(goal.yaw - p.yaw, 2.0 * PI).abs() < 0.35 {
                self.substep = 2;
                ctx.gripper.issue(level_command(tg.level), ctx.t, 4.0);
            } else {
                let cx = tg.center[0];
                self.turn_pt = (cx - 0.37f64.copysign(cx), 0.34);
                self.substep = 3;
                self.ctrl.goal = None;
            }
        }
        if self.substep == 3 {
            let yaw = self.ctrl.goal.map_or(p.yaw, |g| g.yaw);
            let (cmd, done) = self.goto(ctx, Pose2D::new(self.turn_pt.0, self.turn_pt.1, yaw), self.normal);
            if done {
                self.substep = 4;
                self.ctrl.goal = None;
            }
            return cmd;
        }
        if self.substep == 4 {
            let (cmd, done) = self.goto(ctx, Pose2D::new(self.turn_pt.0, self.turn_pt.1, goal.yaw), self.normal);
            if done {
                self.substep = 2;
                self.ctrl.goal = None;
                ctx.gripper.issue(level_command(tg.level), ctx.t, 4.0);
            }
            return cmd;
        }
        let (cmd, done) = self.goto(ctx, goal, self.normal);
        if done {
            self.align_iter = 0;
            self.transition(State::Alignment, ctx.t, "reached alignment standoff");
        }
        cmd
    }

    /// Robust estimate of the target stack in robot_base from a stationary window. The stack top is what the
    /// camera measures; its centre is also the bottom stone's, so the result is reported at level 1. For the last
    /// stone of a stack only its top tag is visible: fall back on it with the stack normal from the map.
    fn relative_stone(&self, ctx: &Context) -> Option<RelEstimate> {
        let tg = self.target.as_ref()?;
        let expect = ctx.estimate.pose.to_local(tg.center[0], tg.center[1]);
        let near = |o: &&StoneObservation| (o.center[0] - expect.0).hypot(o.center[1] - expect.1) < 0.12;
        let mut est = None;
        if self.buffer.iter().any(|o| o.face == Face::Side) {
            let near_all: Vec<&StoneObservation> = self.buffer.iter().filter(near).collect();
            let lvl = near_all.iter().map(|o| o.level).max().unwrap_or(0);
            let top: Vec<StoneObservation> = near_all.iter().filter(|o| o.level == lvl).map(|o| (*o).clone()).collect();
            est = robust_stone_estimate(&top).map(|e| RelEstimate {
                center: e.center,
                normal: e.normal,
                count: e.count,
                spread_m: e.spread_m,
                level: e.level,
                top_level: lvl,
            });
        }
        if est.is_none() && tg.level == 1 {
            let top: Vec<&StoneObservation> = self.buffer.iter().filter(|o| o.face == Face::Top).filter(near).collect();
            if top.len() < 3 {
                return None;
            }
            let med = |k: usize| median(&mut top.iter().map(|o| o.center[k]).collect::<Vec<_>>());
            let mut c = [med(0), med(1), med(2)];
            if (c[0] - expect.0).hypot(c[1] - expect.1) < 0.03 {
                // the top tag only confirms the stone is there: use the position measured with the side tag
                c = [expect.0, expect.1, c[2]];
            }
            let yaw = ctx.estimate.pose.yaw;
            let nw = tg.normal;
            let n = [yaw.cos() * nw[0] + yaw.sin() * nw[1], -yaw.sin() * nw[0] + yaw.cos() * nw[1], 0.0];
            let spread = top
                .iter()
                .map(|o| ((o.center[0] - c[0]).powi(2) + (o.center[1] - c[1]).powi(2) + (o.center[2] - c[2]).powi(2)).sqrt())
                .fold(f64::NEG_INFINITY, f64::max);
            est = Some(RelEstimate { center: c, normal: n, count: top.len(), spread_m: spread, level: 1, top_level: 1 });
        }
        est.map(|mut e| {
            e.top_level = 1;
            e
        })
    }

    /// Relative yaw to the stone face: vision fused with the static-map prior (unless the stone has moved).
    fn fuse_relative_yaw(&self, ctx: &Context, pose: &Pose2D, rel_vis: f64) -> (f64, String) {
        let cfg = &self.cfg;
        let Some(q) = self.target.as_ref().map(|tg| quarry(&tg.quarry)) else { return (rel_vis, "vision".into()) };
        let facing = pose.yaw + rel_vis;
        let cands = [wrap(q.long_axis_yaw + PI / 2.0), wrap(q.long_axis_yaw - PI / 2.0)];
        let map_yaw = if wrap(cands[1] - facing).abs() < wrap(cands[0] - facing).abs() { cands[1] } else { cands[0] };
        let rel_map = wrap(map_yaw - pose.yaw);
        if wrap(rel_map - rel_vis).abs() > cfg.stone_moved_yaw_rad {
            return (rel_vis, "vision (stone moved)".into());
        }
        let sm2 = ctx.estimate.sigma_yaw.powi(2) + cfg.quarry_yaw_sigma_rad.powi(2);
        let sv2 = cfg.vision_yaw_sigma_rad.powi(2);
        let w = sv2 / (sv2 + sm2);
        (wrap(rel_vis + w * wrap(rel_map - rel_vis)), format!("map+vision (w_map={w:.2})"))
    }

    fn state_alignment(&mut self, ctx: &mut Context) -> BodyCommand {
        let t = ctx.t;
        match self.substep {
            0 => {
                // measure
                if self.window_start.is_none() {
                    self.window_start = Some(t + 0.1); // let motion settle
                    self.buffer.clear();
                }
                if ctx.robot_camera_time.is_none_or(|rt| t - rt > self.cfg.camera_stale_s) {
                    return BodyCommand::ZERO;
                }
                let ws = self.window_start.expect("window");
                self.buffer.extend(ctx.stone_observations.iter().filter(|o| o.time_s >= ws).cloned());
                if t - ws < self.cfg.align_window_s {
                    return BodyCommand::ZERO;
                }
                let est = match self.relative_stone(ctx) {
                    Some(e) if e.count >= 3 => e,
                    _ => {
                        self.retry("alignment_measure");
                        self.align_iter += 1;
                        if self.align_iter > self.cfg.max_align_iterations {
                            self.fail(t, "perception", "stone not visible during alignment", State::Return);
                            return BodyCommand::ZERO;
                        }
                        self.window_start = None;
                        self.buffer.clear();
                        return BodyCommand::ZERO;
                    }
                };
                let (sx, sy) = (est.center[0], est.center[1]);
                let nn = est.normal[0].hypot(est.normal[1]).max(1e-9);
                let n = (est.normal[0] / nn, est.normal[1] / nn);
                let p = ctx.estimate.pose;
                let rel_vis = (-n.1).atan2(-n.0); // robot yaw error w.r.t. the measured face normal
                let (rel_yaw, yaw_source) = self.fuse_relative_yaw(ctx, &p, rel_vis);
                // The gripper tolerance is on the stone centre in the robot frame: lateral error along robot +Y.
                let (lateral, dist) = (sy, sx);
                self.result.alignments += 1;
                self.log.event(
                    "alignment",
                    json!({"t": t, "iteration": self.align_iter, "stone_robot": est.center, "rel_yaw": rel_yaw, "rel_yaw_vision": rel_vis,
                           "yaw_source": yaw_source, "lateral": lateral, "distance": dist, "count": est.count, "spread": est.spread_m,
                           "level": est.level}),
                );
                let world_c = p.compose(sx, sy);
                let (s, c) = p.yaw.sin_cos();
                let wn = [c * n.0 - s * n.1, s * n.0 + c * n.1];
                let cfg = self.cfg.clone();
                let tg = self.target.as_mut().expect("target");
                tg.center = [world_c.0, world_c.1, est.center[2]];
                tg.normal = wn;
                let ok = lateral.abs() <= cfg.align_lateral_tol_m
                    && rel_yaw.abs() <= cfg.align_yaw_tol_rad
                    && (dist - cfg.align_distance_m).abs() <= cfg.align_distance_tol_m;
                if ok {
                    let lvl = est.top_level.clamp(1, 3);
                    if lvl != tg.level {
                        self.log.event("level_update", json!({"t": t, "previous": tg.level, "level": lvl}));
                    }
                    tg.level = lvl;
                    ctx.gripper.issue(level_command(lvl), t, 4.0);
                    // Apply the measured residual yaw and put the measured centre on the gripper axis.
                    self.substep = 2;
                    self.ctrl.goal = None;
                    let yaw_final = p.yaw + rel_yaw;
                    self.final_goal = Pose2D::new(
                        world_c.0 - cfg.grasp_distance_m * yaw_final.cos(),
                        world_c.1 - cfg.grasp_distance_m * yaw_final.sin(),
                        yaw_final,
                    );
                    self.log.event("final_approach", json!({"t": t, "goal": self.final_goal.as_list()}));
                    return BodyCommand::ZERO;
                }
                self.align_iter += 1;
                self.retry("alignment_iteration");
                if self.align_iter > cfg.max_align_iterations {
                    let detail = format!("not converged: lateral={:.1}mm yaw={:.2}deg", lateral * 1000.0, rel_yaw.to_degrees());
                    self.fail(t, "alignment", &detail, State::Return);
                    return BodyCommand::ZERO;
                }
                self.substep = 1;
                self.ctrl.goal = None;
                let yaw_goal = p.yaw + rel_yaw;
                self.corr_goal = Pose2D::new(
                    world_c.0 - cfg.align_distance_m * yaw_goal.cos(),
                    world_c.1 - cfg.align_distance_m * yaw_goal.sin(),
                    yaw_goal,
                );
                BodyCommand::ZERO
            }
            1 => {
                // correct
                let (cmd, done) = self.goto(ctx, self.corr_goal, self.slow);
                if done {
                    self.substep = 0;
                    self.window_start = None;
                    self.buffer.clear();
                }
                cmd
            }
            3 => {
                // back off after a failed grasp, then re-measure
                if ctx.gripper.poll(t).is_some_and(|a| !a.done) {
                    return BodyCommand::ZERO;
                }
                let tg = self.target.clone().expect("target");
                let goal = Self::standoff(tg.center, tg.normal, self.cfg.align_distance_m);
                let (cmd, done) = self.goto(ctx, goal, self.slow);
                if done {
                    self.substep = 0;
                    self.window_start = None;
                    self.buffer.clear();
                    ctx.gripper.issue(level_command(tg.level), t, 4.0);
                }
                cmd
            }
            2 => {
                // blind final approach on odometry (stone too close for the camera)
                if ctx.gripper.busy() {
                    ctx.gripper.poll(t);
                    return BodyCommand::ZERO;
                }
                let (cmd, done) = self.goto(ctx, self.final_goal, self.slow);
                if done {
                    self.transition(State::Grasp, t, "final approach complete");
                }
                cmd
            }
            _ => BodyCommand::ZERO,
        }
    }

    /// Closing is blocked when the stone sits a few mm off the axis: re-open and nudge sideways (+3 mm, -3 mm)
    /// rather than backing off and re-measuring.
    fn state_grasp(&mut self, ctx: &mut Context) -> BodyCommand {
        let t = ctx.t;
        if self.substep == 5 || self.substep == 6 {
            if ctx.gripper.poll(t).is_some_and(|a| !a.done) {
                return BodyCommand::ZERO;
            }
            let p = ctx.estimate.pose;
            if self.substep == 5 {
                let dy = self.micro_shift;
                self.micro_goal = Pose2D::new(p.x - p.yaw.sin() * dy, p.y + p.yaw.cos() * dy, p.yaw);
                self.substep = 6;
                self.ctrl.goal = None;
            }
            let (cmd, done) = self.goto(ctx, self.micro_goal, self.slow);
            if done {
                self.substep = 0;
                self.grasp_attempts -= 1; // the nudge is not a full attempt
                self.ctrl.goal = None;
            }
            return cmd;
        }
        if self.substep == 1 {
            let a = ctx.gripper.poll(t).cloned();
            if let Some(a) = a.filter(|a| a.done && !a.success && a.detail.contains("bloqu")) {
                let tries = self.micro_tries.get(&self.job_i).copied().unwrap_or(0);
                if tries < 2 {
                    self.micro_tries.insert(self.job_i, tries + 1);
                    self.micro_shift = if tries == 0 { 0.003 } else { -0.006 };
                    self.log.event("grasp_nudge", json!({"t": t, "shift": self.micro_shift, "detail": a.detail}));
                    ctx.gripper.issue(GripperCommand::Open, t, 4.0);
                    self.substep = 5;
                    return BodyCommand::ZERO;
                }
            }
        }
        // MatchStrategy.state_grasp
        if self.substep == 0 {
            ctx.gripper.issue(GripperCommand::Close, t, 3.0);
            self.grasp_attempts += 1;
            self.substep = 1;
            return BodyCommand::ZERO;
        }
        let Some(a) = ctx.gripper.poll(t).cloned() else { return BodyCommand::ZERO };
        if !a.done {
            return BodyCommand::ZERO;
        }
        let holding = ctx.gripper.robot.gripper_feedback().is_some_and(|f| f.holding);
        self.log.event("grasp_result", json!({"t": t, "success": a.success, "detail": a.detail, "holding": holding, "attempt": self.grasp_attempts}));
        if a.success {
            self.result.grasp_success = true;
            self.transition(State::Lift, t, "grasp confirmed by actuator feedback");
            return BodyCommand::ZERO;
        }
        self.retry("grasp");
        if self.grasp_attempts >= self.cfg.max_grasp_attempts as i32 {
            ctx.gripper.issue(GripperCommand::Open, t, 4.0);
            let detail = format!("failed after {} attempts ({})", self.grasp_attempts, a.detail);
            self.fail(t, "grasp", &detail, State::Return);
            return BodyCommand::ZERO;
        }
        ctx.gripper.issue(GripperCommand::Open, t, 4.0);
        self.align_iter = 0;
        self.transition(State::Alignment, t, &format!("grasp retry ({})", a.detail));
        self.substep = 3; // back off first
        BodyCommand::ZERO
    }

    /// With a carried stack the simulator raises the payload by `stack_lift_m` only: wait until the jaws reach
    /// the height they were sent to.
    fn state_lift(&mut self, ctx: &mut Context) -> BodyCommand {
        let t = ctx.t;
        if self.substep == 0 {
            ctx.gripper.issue(GripperCommand::Lift, t, 4.0);
            self.substep = 1;
            return BodyCommand::ZERO;
        }
        let fb = ctx.gripper.robot.gripper_feedback();
        let Some(a) = ctx.gripper.action.as_mut() else { return BodyCommand::ZERO };
        let Some(fb) = fb else { return BodyCommand::ZERO };
        if t - a.issued_at < 0.1 {
            return BodyCommand::ZERO;
        }
        if (fb.status == LIFT_BLOCKED || fb.status == JAWS_BLOCKED) && t - a.issued_at > 0.3 {
            (a.done, a.success, a.detail) = (true, false, fb.status.clone());
            self.fail(t, "lift", &fb.status, State::Return);
            return BodyCommand::ZERO;
        }
        if (fb.height_m - fb.target_height_m).abs() <= self.plan.lift_tolerance_m {
            (a.done, a.success, a.detail) = (true, true, fb.status.clone());
            self.log.event("stack_lifted", json!({"t": t, "height": fb.height_m, "status": fb.status}));
            self.transition(State::Transport, t, &format!("payload raised to {:.3} m ({})", fb.height_m, fb.status));
            return BodyCommand::ZERO;
        }
        if t - a.issued_at > a.timeout_s {
            let detail = format!("timeout ({})", fb.status);
            (a.done, a.success, a.detail) = (true, false, detail.clone());
            self.fail(t, "lift", &detail, State::Return);
        }
        BodyCommand::ZERO
    }

    fn stone_lost(&mut self, ctx: &Context) -> bool {
        let lost = ctx.gripper.robot.gripper_feedback().is_some_and(|f| !f.holding) && self.cfg.grasp_policy == "simulated_holding";
        if lost {
            self.fail(ctx.t, "grasp", "stone lost during transport (holding feedback)", State::Return);
        }
        lost
    }

    fn state_transport(&mut self, ctx: &mut Context) -> BodyCommand {
        if self.substep == 40 {
            // safe turn towards the drop heading, stack in the jaws
            if self.stone_lost(ctx) {
                return BodyCommand::ZERO;
            }
            let (cmd, done) = self.turn_step(ctx, self.carry);
            if done {
                self.substep = 2;
                self.ctrl.goal = None;
            }
            return cmd;
        }
        let cmd = self.full_transport(ctx);
        if let Some(q) = self.job.as_ref().map(|j| j.quarry.clone()) {
            let n = self.taken.get(&q).copied().unwrap_or(0);
            if 0 < n && n < FULL_STACK {
                self.taken.insert(q, FULL_STACK); // the whole stack left the quarry: no longer an obstacle
            }
        }
        if self.state == State::Transport && self.substep == 4 {
            let yaw = self.job.as_ref().expect("job").drop_pose.yaw;
            self.plan_turn(ctx, yaw, "transport");
            self.substep = 40;
        }
        cmd
    }

    fn full_transport(&mut self, ctx: &mut Context) -> BodyCommand {
        if self.stone_lost(ctx) {
            return BodyCommand::ZERO;
        }
        let job = self.job.clone().expect("job");
        if self.substep == 0 {
            // back away from the stack along the approach normal
            let tg = self.target.clone().expect("target");
            let goal = Self::standoff(tg.center, tg.normal, self.cfg.backoff_distance_m);
            let (cmd, done) = self.goto(ctx, goal, self.carry);
            if done {
                *self.taken.entry(job.quarry.clone()).or_insert(0) += 1;
                // simulated_holding policy: no visual cross-check, rotate towards the drop heading next
                self.substep = 4;
                self.ctrl.goal = None;
            }
            return cmd;
        }
        let (cmd, done) = self.goto(ctx, job.drop_pose, self.carry);
        if done {
            self.transition(State::Release, ctx.t, &format!("at drop pose for {} level {}", job.zone, job.drop_level));
        }
        cmd
    }

    fn state_release(&mut self, ctx: &mut Context) -> BodyCommand {
        if self.substep < 3 {
            let cmd = self.full_release(ctx);
            if self.substep == 3 && self.counted_release != Some(self.job_i) {
                self.counted_release = Some(self.job_i);
                let levels = self.target.as_ref().and_then(|tg| tg.stack_top_level).filter(|&l| l > 0).unwrap_or(FULL_STACK);
                self.result.stacks_placed += 1;
                self.result.stones_placed += levels.saturating_sub(1) as u64;
            }
            return cmd;
        }
        if self.substep == 3 {
            // Reverse straight out: the open jaws slide off the stone ends, and the quarry behind is empty.
            let lim = MotionLimits { pos_tolerance: 0.02, settle_s: 0.0, ..self.precise };
            let (cmd, done) = self.goto(ctx, self.backoff_goal, lim);
            if done {
                let yaw = self.next_heading(ctx.t);
                self.plan_turn(ctx, yaw, "after release");
                self.substep = 30;
            }
            return cmd;
        }
        let (cmd, done) = self.turn_step(ctx, self.normal);
        if done {
            self.next_job(ctx.t);
        }
        cmd
    }

    fn full_release(&mut self, ctx: &mut Context) -> BodyCommand {
        let t = ctx.t;
        let job = self.job.clone().expect("job");
        if self.substep == 0 {
            ctx.gripper.issue(level_command(job.drop_level), t, 4.0);
            self.substep = 1;
            return BodyCommand::ZERO;
        }
        let a = ctx.gripper.poll(t).cloned();
        if a.as_ref().is_some_and(|a| !a.done) {
            return BodyCommand::ZERO;
        }
        if self.substep == 1 {
            if let Some(a) = a.filter(|a| !a.success) {
                self.log.event("release_warning", json!({"t": t, "detail": a.detail}));
            }
            ctx.gripper.issue(GripperCommand::Open, t, 4.0);
            self.open_t = t;
            self.substep = 2;
            return BodyCommand::ZERO;
        }
        if t - self.open_t < 1.3 {
            return BodyCommand::ZERO; // the jaws must be fully apart before any motion, or they drag the stone
        }
        let p = ctx.estimate.pose;
        let (sx, sy) = p.compose(GRIPPER_REACH_M, 0.0);
        let z = zone(&job.zone);
        let fp = stone_footprint(sx, sy, p.yaw + PI / 2.0);
        let placed = json!({"job": self.job_i, "level": job.drop_level, "x": sx, "y": sy, "zone": job.zone,
                            "in_zone": z.overlaps(&fp), "fully_in_zone": z.contains(&fp), "placed_at": t});
        self.log.event("release", json!({"t": t, "placement": placed}));
        self.result.placements.push(placed);
        self.result.stones_placed += 1;
        self.result.release_done = true;
        if job.drop_level == 1 {
            self.built.push((z.center.0, z.center.1, z.axis_yaw()));
        }
        let b = self.plan.release_backoff_m;
        self.backoff_goal = Pose2D::new(p.x - p.yaw.cos() * b, p.y - p.yaw.sin() * b, p.yaw);
        self.substep = 3;
        self.ctrl.goal = None;
        BodyCommand::ZERO
    }

    fn state_return(&mut self, ctx: &mut Context) -> BodyCommand {
        let t = ctx.t;
        if self.substep == 0 {
            ctx.gripper.issue(GripperCommand::Open, t, 4.0); // free the jaws (no-op if already open)
            self.plan_turn(ctx, self.cfg.arrival_pose.2, "return");
            self.substep = 10;
        } else if ctx.gripper.busy() {
            ctx.gripper.poll(t);
        }
        if self.substep == 10 {
            let (cmd, done) = self.turn_step(ctx, self.normal);
            if !done {
                return cmd;
            }
            self.substep = 2; // FullMatchStrategy: drive to the arrival pose
            self.ctrl.goal = None;
        }
        if ctx.gripper.busy() {
            ctx.gripper.poll(t);
        }
        let (ax, ay, ayaw) = self.cfg.arrival_pose;
        let (cmd, done) = self.goto(ctx, Pose2D::new(ax, ay, ayaw), self.normal);
        if done {
            let pose = ctx.estimate.pose;
            let inside = throne_room().contains(&robot_footprint(&pose));
            self.result.returned = true;
            self.result.arrival_estimate = Some(json!({"inside": inside, "pose": pose.as_list()}));
            self.transition(State::SafeStop, t, &format!("arrived (estimated fully inside: {inside})"));
        }
        cmd
    }
}

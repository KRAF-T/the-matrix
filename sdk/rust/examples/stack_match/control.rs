//! Closed-loop motion on the estimated pose, holonomic mecanum base (port of `autonomy/control.py`).
//!
//! Measured command interval, delay compensation, gain bounded by the period, vector acceleration limits,
//! wheel-saturation scaling and a hold band around the goal: see the Python module docstring.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};

use crate::geometry::{wrap, Pose2D};

// Scale of the normalised bridge commands; must match the simulator's limits (`apply_bridge_limits`).
static MAX_LINEAR_BITS: AtomicU64 = AtomicU64::new(0x3FD6666666666666); // 0.35
static MAX_TURN_BITS: AtomicU64 = AtomicU64::new(0x3FF999999999999A); // 1.6

pub fn set_bridge_limits(max_linear_m_s: f64, max_turn_rad_s: f64) {
    MAX_LINEAR_BITS.store(max_linear_m_s.to_bits(), Ordering::Relaxed);
    MAX_TURN_BITS.store(max_turn_rad_s.to_bits(), Ordering::Relaxed);
}

pub fn max_linear() -> f64 {
    f64::from_bits(MAX_LINEAR_BITS.load(Ordering::Relaxed))
}

pub fn max_turn() -> f64 {
    f64::from_bits(MAX_TURN_BITS.load(Ordering::Relaxed))
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotionLimits {
    pub max_speed: f64,
    pub max_turn: f64,
    pub accel: f64,
    pub turn_accel: f64,
    pub k_pos: f64,
    pub k_yaw: f64,
    pub min_speed: f64,
    pub min_turn: f64,
    pub pos_tolerance: f64,
    pub yaw_tolerance: f64,
    pub settle_s: f64,
    pub gain_period_product: f64,
    pub latency_s: f64,
    pub max_prediction_s: f64,
    pub hold_exit_factor: f64,
    pub hold_exit_s: f64,
    pub stale_pose_s: f64,
    pub jump_m: f64,
    pub wheel_lever_m: f64,
}

impl Default for MotionLimits {
    fn default() -> Self {
        Self {
            max_speed: 0.30,
            max_turn: 1.2,
            accel: 0.5,
            turn_accel: 3.0,
            k_pos: 2.0,
            k_yaw: 2.5,
            min_speed: 0.015,
            min_turn: 0.06,
            pos_tolerance: 0.01,
            yaw_tolerance: 0.02,
            settle_s: 0.15,
            gain_period_product: 0.5,
            latency_s: 0.010,
            max_prediction_s: 0.15,
            hold_exit_factor: 2.0,
            hold_exit_s: 0.2,
            stale_pose_s: 0.25,
            jump_m: 0.02,
            wheel_lever_m: 0.2135,
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BodyCommand {
    pub vx: f64,
    pub vy: f64,
    pub wz: f64,
}

impl BodyCommand {
    pub const ZERO: BodyCommand = BodyCommand { vx: 0.0, vy: 0.0, wz: 0.0 };

    /// (forward, right, turn) in bridge units.
    pub fn normalised(&self) -> (f64, f64, f64) {
        let (lin, turn) = (max_linear(), max_turn());
        ((self.vx / lin).clamp(-1.0, 1.0), (-self.vy / lin).clamp(-1.0, 1.0), (self.wz / turn).clamp(-1.0, 1.0))
    }

    pub fn is_zero(&self) -> bool {
        self.vx.abs() < 1e-6 && self.vy.abs() < 1e-6 && self.wz.abs() < 1e-6
    }
}

/// Largest speed from which a robot that revises its command every `tau` stops within `distance`.
pub fn braking_speed(distance: f64, accel: f64, tau: f64) -> f64 {
    if distance <= 0.0 || accel <= 0.0 {
        return 0.0;
    }
    let at = accel * tau;
    (at * at + 2.0 * accel * distance).sqrt() - at
}

/// Drive to a goal pose; `rotate_first` turns before translating.
pub struct PoseController {
    pub limits: MotionLimits,
    pub goal: Option<Pose2D>,
    rotate_first: bool,
    reached_since: Option<f64>,
    pub holding: bool,
    outside_since: Option<f64>,
    period: Option<f64>,
    pub jumps: u64,
    last: BodyCommand,
    last_t: Option<f64>,
    history: VecDeque<(f64, BodyCommand)>,
    last_pose: Option<Pose2D>,
}

const PERIOD_SMOOTHING: f64 = 0.3;
const HISTORY_LEN: usize = 64;

impl PoseController {
    pub fn new(limits: MotionLimits) -> Self {
        Self {
            limits,
            goal: None,
            rotate_first: false,
            reached_since: None,
            holding: false,
            outside_since: None,
            period: None,
            jumps: 0,
            last: BodyCommand::ZERO,
            last_t: None,
            history: VecDeque::with_capacity(HISTORY_LEN),
            last_pose: None,
        }
    }

    pub fn set_goal(&mut self, goal: Pose2D, rotate_first: bool, limits: MotionLimits) {
        self.goal = Some(goal);
        self.rotate_first = rotate_first;
        self.limits = limits;
        self.reached_since = None;
        self.holding = false;
    }

    fn errors(&self, pose: &Pose2D) -> (f64, f64, f64) {
        let g = self.goal.expect("goal set");
        let (ex, ey) = pose.to_local(g.x, g.y);
        (ex, ey, wrap(g.yaw - pose.yaw))
    }

    fn update_period(&mut self, t: f64) -> Option<f64> {
        let last_t = self.last_t?;
        let dt = t - last_t;
        if !(0.0 < dt && dt < 1.0) {
            return self.period;
        }
        let smooth = match self.period {
            None => dt,
            Some(p) => (1.0 - PERIOD_SMOOTHING) * p + PERIOD_SMOOTHING * dt,
        };
        self.period = Some(smooth);
        Some(smooth.max(dt))
    }

    /// Pose at `t` from the estimate at `pose_time` and the commands sent since (bounded horizon).
    fn predict(&self, pose: &Pose2D, pose_time: Option<f64>, t: f64) -> Pose2D {
        let Some(pose_time) = pose_time else { return *pose };
        if self.history.is_empty() {
            return *pose;
        }
        let start = pose_time.max(t - self.limits.max_prediction_s);
        if t <= start {
            return *pose;
        }
        let (mut x, mut y, mut yaw) = (pose.x, pose.y, pose.yaw);
        let n = self.history.len();
        for i in 0..n {
            let (ti, cmd) = self.history[i];
            let t_next = if i + 1 < n { self.history[i + 1].0 } else { t };
            let (a, b) = (ti.max(start), t_next.min(t));
            if b <= a {
                continue;
            }
            let dt = b - a;
            let (s, c) = (yaw + 0.5 * cmd.wz * dt).sin_cos();
            x += (cmd.vx * c - cmd.vy * s) * dt;
            y += (cmd.vx * s + cmd.vy * c) * dt;
            yaw = wrap(yaw + cmd.wz * dt);
        }
        Pose2D::new(x, y, yaw)
    }

    fn note_jump(&mut self, pose: &Pose2D, t: f64) {
        let last = self.last_pose.replace(*pose);
        let (Some(last), Some(last_t)) = (last, self.last_t) else { return };
        let dt = (t - last_t).max(0.0);
        let moved = (pose.x - last.x).hypot(pose.y - last.y);
        let expected = self.last.vx.hypot(self.last.vy) * dt;
        if moved - expected > self.limits.jump_m {
            self.jumps += 1;
        }
    }

    pub fn step(&mut self, pose: &Pose2D, t: f64, pose_time: Option<f64>) -> (BodyCommand, bool) {
        let lim = self.limits;
        let period = self.update_period(t);
        let period_t = period.unwrap_or(0.05);
        self.note_jump(pose, t);
        let pose_age = pose_time.map_or(0.0, |pt| (t - pt).max(0.0));

        // Done / hold decisions use the measured pose; the command uses the predicted one.
        let (ex_m, ey_m, eyaw_m) = self.errors(pose);
        let dist_m = ex_m.hypot(ey_m);
        let within = dist_m <= lim.pos_tolerance && eyaw_m.abs() <= lim.yaw_tolerance;
        if self.holding {
            if within {
                self.outside_since = None;
            } else if self.outside_since.is_none() {
                self.outside_since = Some(t);
            }
            let far = dist_m > lim.hold_exit_factor * lim.pos_tolerance || eyaw_m.abs() > lim.hold_exit_factor * lim.yaw_tolerance;
            if far || self.outside_since.is_some_and(|o| t - o >= lim.hold_exit_s) {
                self.holding = false;
                self.reached_since = None;
                self.outside_since = None;
            }
        } else if within {
            self.holding = true;
            self.outside_since = None;
        }
        if self.holding {
            let since = *self.reached_since.get_or_insert(t);
            let done = within && t - since >= lim.settle_s;
            return self.emit(BodyCommand::ZERO, t, done);
        }

        let predicted = self.predict(pose, pose_time, t);
        let (ex, ey, eyaw) = self.errors(&predicted);
        let dist = ex.hypot(ey);
        let tau = period_t + lim.latency_s;
        let k_pos = lim.k_pos.min(lim.gain_period_product / period_t);
        let k_yaw = lim.k_yaw.min(lim.gain_period_product / period_t);

        // Heading.
        let mut w = k_yaw * eyaw;
        w = w.abs().min(lim.max_turn).min(braking_speed(eyaw.abs(), lim.turn_accel, tau)).copysign(w);
        if eyaw.abs() > 0.5 * lim.yaw_tolerance {
            w = w.abs().max(lim.min_turn.min(0.5 * eyaw.abs() / period_t)).copysign(eyaw);
        } else {
            w = 0.0;
        }
        // Translation.
        let (mut vx, mut vy);
        if self.rotate_first && eyaw.abs() > 0.15f64.max(3.0 * lim.yaw_tolerance) {
            vx = 0.0;
            vy = 0.0;
        } else {
            let mut speed = lim.max_speed.min(k_pos * dist).min(braking_speed(dist, lim.accel, tau));
            if dist > 0.5 * lim.pos_tolerance {
                speed = speed.max(lim.min_speed.min(0.5 * dist / period_t));
            } else {
                speed = 0.0;
            }
            (vx, vy) = if dist > 1e-9 { (speed * ex / dist, speed * ey / dist) } else { (0.0, 0.0) };
        }
        // Stale pose: slow down rather than extrapolate further.
        if pose_age > lim.stale_pose_s {
            let scale = (1.0 - (pose_age - lim.stale_pose_s) / lim.stale_pose_s).max(0.0);
            vx *= scale;
            vy *= scale;
            w *= scale;
        }
        let mut cmd = BodyCommand { vx, vy, wz: w };
        self.limit_acceleration(&mut cmd, t, period_t);
        self.limit_wheels(&mut cmd);
        self.emit(cmd, t, false)
    }

    fn limit_acceleration(&self, cmd: &mut BodyCommand, t: f64, period: f64) {
        let lim = &self.limits;
        let dt = self.last_t.map_or(period, |lt| t - lt).clamp(1e-3, 0.25);
        let (dvx, dvy) = (cmd.vx - self.last.vx, cmd.vy - self.last.vy);
        let dv = dvx.hypot(dvy);
        if dv > lim.accel * dt {
            let s = lim.accel * dt / dv;
            cmd.vx = self.last.vx + dvx * s;
            cmd.vy = self.last.vy + dvy * s;
        }
        let dw = cmd.wz - self.last.wz;
        if dw.abs() > lim.turn_accel * dt {
            cmd.wz = self.last.wz + (lim.turn_accel * dt).copysign(dw);
        }
    }

    fn limit_wheels(&self, cmd: &mut BodyCommand) {
        let peak = cmd.vx.abs() + cmd.vy.abs() + self.limits.wheel_lever_m * cmd.wz.abs();
        let lin = max_linear();
        if peak > lin && lin > 0.0 {
            let s = lin / peak;
            cmd.vx *= s;
            cmd.vy *= s;
            cmd.wz *= s;
        }
    }

    fn emit(&mut self, cmd: BodyCommand, t: f64, done: bool) -> (BodyCommand, bool) {
        let cmd = if done { BodyCommand::ZERO } else { cmd };
        self.last = cmd;
        self.last_t = Some(t);
        if self.history.len() == HISTORY_LEN {
            self.history.pop_front();
        }
        self.history.push_back((t, cmd));
        (cmd, done)
    }

    /// Forget the command history (the goal is kept, as in the Python controller).
    pub fn reset(&mut self) {
        self.last = BodyCommand::ZERO;
        self.last_t = None;
        self.history.clear();
        self.last_pose = None;
        self.holding = false;
    }
}

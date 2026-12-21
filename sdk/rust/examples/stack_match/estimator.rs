//! Planar state estimation: wheel odometry + gyro heading complementary fusion (port of `autonomy/estimator.py`).

use std::collections::VecDeque;

use match_sdk::contracts::{ImuSample, WheelEncoderSample};
use serde::Deserialize;

use crate::geometry::{wrap, Pose2D};
use crate::odometry::{integrate, GyroHeading, MecanumOdometry, OdometryIncrement};

#[derive(Debug, Clone, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct EstimatorConfig {
    pub gyro_weight: f64,
    pub translation_noise: f64,
    pub lateral_noise: f64,
    pub random_walk: f64,
    pub rotation_noise: f64,
    pub heading_drift_rad_s: f64,
    pub slip_rate_threshold: f64,
    pub slip_hold_s: f64,
    pub residual_threshold: f64,
    pub slip_penalty_m: f64,
    pub max_gyro_wait_s: f64,
    pub zupt_after_s: f64,
    pub zupt_bias_gain: f64,
    pub fix_sigma_floor_m: f64,
    pub good_xy: f64,
    pub good_yaw: f64,
    pub degraded_xy: f64,
    pub degraded_yaw: f64,
}

impl Default for EstimatorConfig {
    fn default() -> Self {
        Self {
            gyro_weight: 0.95,
            translation_noise: 0.02,
            lateral_noise: 0.06,
            random_walk: 0.003,
            rotation_noise: 0.005,
            heading_drift_rad_s: 0.0005,
            slip_rate_threshold: 0.20,
            slip_hold_s: 0.15,
            residual_threshold: 0.05,
            slip_penalty_m: 0.01,
            max_gyro_wait_s: 0.15,
            zupt_after_s: 0.3,
            zupt_bias_gain: 0.02,
            fix_sigma_floor_m: 0.008,
            good_xy: 0.04,
            good_yaw: 0.05,
            degraded_xy: 0.08,
            degraded_yaw: 0.12,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Confidence {
    Good,
    Degraded,
    Lost,
}

impl Confidence {
    pub fn as_str(self) -> &'static str {
        match self {
            Confidence::Good => "good",
            Confidence::Degraded => "degraded",
            Confidence::Lost => "lost",
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct EstimateSnapshot {
    pub time_s: f64,
    pub pose: Pose2D,
    pub sigma_xy: f64,
    pub sigma_yaw: f64,
    pub confidence: Confidence,
}

pub struct StateEstimator {
    pub cfg: EstimatorConfig,
    pub odometry: MecanumOdometry,
    pub gyro: GyroHeading,
    x: f64,
    y: f64,
    yaw: f64,
    sys_xy: f64,
    var_xy: f64,
    pub var_yaw: f64,
    time: f64,
    vx: f64,
    vy: f64,
    wz: f64,
    gyro_t: Vec<f64>,
    gyro_h: Vec<f64>,
    gyro_heading: f64,
    pending: VecDeque<OdometryIncrement>,
    history: VecDeque<(f64, f64, f64, f64)>,
    slip_time: f64,
    slip_active: bool,
    pub slip_events: u64,
    pub residual_events: u64,
    pub fixes: u64,
    pub fix_rejections: u64,
    pub gyro_fallbacks: u64,
    pub last_encoder_time: Option<f64>,
    pub last_imu_time: Option<f64>,
    pub travel_m: f64,
    still: VecDeque<(f64, f64, f64, f64)>,
    stationary_since: Option<f64>,
    pub zupt_active: bool,
    pub zupt_updates: u64,
}

const HISTORY_LEN: usize = 2000;

impl StateEstimator {
    pub fn new(initial: Pose2D, odometry: MecanumOdometry, gyro: GyroHeading, cfg: EstimatorConfig) -> Self {
        let (initial_sigma_xy, initial_sigma_yaw) = (0.005, 0.005);
        let mut history = VecDeque::with_capacity(HISTORY_LEN);
        history.push_back((0.0, initial.x, initial.y, initial.yaw));
        Self {
            cfg,
            odometry,
            gyro,
            x: initial.x,
            y: initial.y,
            yaw: initial.yaw,
            sys_xy: initial_sigma_xy,
            var_xy: 0.0,
            var_yaw: initial_sigma_yaw * initial_sigma_yaw,
            time: 0.0,
            vx: 0.0,
            vy: 0.0,
            wz: 0.0,
            gyro_t: Vec::new(),
            gyro_h: Vec::new(),
            gyro_heading: 0.0,
            pending: VecDeque::new(),
            history,
            slip_time: 0.0,
            slip_active: false,
            slip_events: 0,
            residual_events: 0,
            fixes: 0,
            fix_rejections: 0,
            gyro_fallbacks: 0,
            last_encoder_time: None,
            last_imu_time: None,
            travel_m: 0.0,
            still: VecDeque::new(),
            stationary_since: None,
            zupt_active: false,
            zupt_updates: 0,
        }
    }

    fn push_history(&mut self) {
        if self.history.len() == HISTORY_LEN {
            self.history.pop_front();
        }
        self.history.push_back((self.time, self.x, self.y, self.yaw));
    }

    // -- sensor inputs ---------------------------------------------------------------------------------------------
    pub fn on_imu(&mut self, sample: &ImuSample) {
        self.last_imu_time = Some(sample.metadata.acquisition_time_s);
        let Some(inc) = self.gyro.update(sample) else {
            if self.gyro_t.is_empty() {
                self.gyro_t.push(sample.metadata.acquisition_time_s);
                self.gyro_h.push(0.0);
            }
            return;
        };
        if inc.gap {
            self.var_yaw += (0.002 * inc.dt_s / 0.01).powi(2);
        }
        self.gyro_heading += inc.dyaw_rad;
        self.gyro_t.push(inc.time_s);
        self.gyro_h.push(self.gyro_heading);
        if self.gyro_t.len() > 4000 {
            self.gyro_t.drain(..2000);
            self.gyro_h.drain(..2000);
        }
        self.drain();
    }

    pub fn on_encoders(&mut self, sample: &WheelEncoderSample) {
        self.last_encoder_time = Some(sample.metadata.acquisition_time_s);
        if let Some(inc) = self.odometry.update(sample) {
            self.pending.push_back(inc);
            self.drain();
        }
    }

    /// Controller hint: zero velocity is being commanded (needed for zero-velocity updates).
    pub fn set_commanded_stationary(&mut self, stationary: bool, time_s: f64) {
        if !stationary {
            self.stationary_since = None;
        } else if self.stationary_since.is_none() {
            self.stationary_since = Some(time_s);
        }
    }

    /// Apply odometry that has waited too long for gyro coverage (missing IMU).
    pub fn flush(&mut self, now_s: f64) {
        while let Some(inc) = self.pending.front().copied() {
            if now_s - inc.time_s <= self.cfg.max_gyro_wait_s {
                break;
            }
            self.pending.pop_front();
            self.apply(&inc, None);
        }
    }

    // -- internals ---------------------------------------------------------------------------------------------------
    fn gyro_at(&self, t: f64) -> Option<f64> {
        let ts = &self.gyro_t;
        if ts.is_empty() || t < ts[0] || t > *ts.last().unwrap() {
            return None;
        }
        let i = ts.partition_point(|&v| v < t); // bisect_left
        if ts[i] == t || i == 0 {
            return Some(self.gyro_h[i]);
        }
        let (t0, t1) = (ts[i - 1], ts[i]);
        let a = (t - t0) / (t1 - t0);
        Some(self.gyro_h[i - 1] * (1.0 - a) + self.gyro_h[i] * a)
    }

    fn drain(&mut self) {
        while let Some(inc) = self.pending.front().copied() {
            if self.gyro_t.last().is_none_or(|&last| last < inc.time_s) {
                return;
            }
            let h1 = self.gyro_at(inc.time_s);
            let h0 = self.gyro_at(inc.time_s - inc.dt_s);
            self.pending.pop_front();
            let d = match (h0, h1) {
                (Some(a), Some(b)) => Some(b - a),
                _ => None,
            };
            self.apply(&inc, d);
        }
    }

    fn apply(&mut self, inc: &OdometryIncrement, mut gyro_dyaw: Option<f64>) {
        let cfg = self.cfg.clone();
        self.still.push_back((inc.time_s, inc.dx_m, inc.dy_m, inc.dyaw_rad));
        while self.still.front().is_some_and(|v| v.0 < inc.time_s - cfg.zupt_after_s) {
            self.still.pop_front();
        }
        let span = inc.time_s - self.still[0].0 + inc.dt_s;
        let net = self.still.iter().fold((0.0, 0.0, 0.0), |acc, v| (acc.0 + v.1, acc.1 + v.2, acc.2 + v.3));
        let commanded_still = self.stationary_since.is_some_and(|s| inc.time_s - s >= cfg.zupt_after_s);
        self.zupt_active =
            commanded_still && span >= cfg.zupt_after_s * 0.9 && net.0.hypot(net.1) < 0.0008 && net.2.abs() < 0.004;
        if self.zupt_active {
            if let Some(g) = gyro_dyaw {
                // Zero-velocity update: the residual gyro rate is bias.
                self.gyro.bias += cfg.zupt_bias_gain * g / inc.dt_s;
                self.zupt_updates += 1;
                gyro_dyaw = Some(0.0);
            }
        }
        let fused = match gyro_dyaw {
            None => {
                self.gyro_fallbacks += 1;
                self.var_yaw += (cfg.rotation_noise * 5.0 * inc.dyaw_rad.abs()).powi(2);
                inc.dyaw_rad
            }
            Some(g) => {
                let mismatch = (inc.dyaw_rad - g).abs() / inc.dt_s;
                let fused = if mismatch > cfg.slip_rate_threshold { g } else { cfg.gyro_weight * g + (1.0 - cfg.gyro_weight) * inc.dyaw_rad };
                if mismatch > cfg.slip_rate_threshold {
                    self.slip_time += inc.dt_s;
                } else {
                    self.slip_time = (self.slip_time - inc.dt_s).max(0.0);
                }
                let was = self.slip_active;
                self.slip_active = self.slip_time >= cfg.slip_hold_s;
                if self.slip_active && !was {
                    self.slip_events += 1;
                }
                fused
            }
        };
        if inc.residual_m_s.abs() > cfg.residual_threshold {
            self.residual_events += 1;
        }
        let (x, y, yaw) = integrate((self.x, self.y, self.yaw), inc, Some(fused));
        self.x = x;
        self.y = y;
        self.yaw = wrap(yaw);
        let dist = inc.dx_m.hypot(inc.dy_m);
        self.travel_m += dist;
        let mut sys_growth = cfg.translation_noise * dist + cfg.lateral_noise * inc.dy_m.abs();
        sys_growth += self.var_yaw.sqrt() * dist;
        if self.slip_active {
            sys_growth += cfg.slip_penalty_m * inc.dt_s;
        }
        self.sys_xy += sys_growth;
        self.var_xy += cfg.random_walk.powi(2) * dist;
        let moving = dist > 1e-5 || fused.abs() > 1e-5;
        self.var_yaw += (cfg.rotation_noise * fused.abs()).powi(2) + if moving { cfg.heading_drift_rad_s.powi(2) * inc.dt_s } else { 0.0 };
        self.vx = inc.vx_m_s;
        self.vy = inc.vy_m_s;
        self.wz = fused / inc.dt_s;
        self.time = inc.time_s;
        self.push_history();
    }

    // -- absolute corrections --------------------------------------------------------------------------------------
    /// Fuse an absolute pose observation taken at `time_s` (scalar Kalman-style); `direction` restricts the
    /// position correction to that axis.
    #[allow(clippy::too_many_arguments)]
    pub fn apply_absolute(&mut self, time_s: f64, x: f64, y: f64, yaw: f64, sigma_xy: f64, sigma_yaw: f64, direction: Option<(f64, f64)>) -> bool {
        let gate_sigma = 3.0;
        let Some(past) = self.pose_at(time_s) else { return false };
        let (mut dx, mut dy, dyaw) = (x - past.x, y - past.y, wrap(yaw - past.yaw));
        if let Some((ux, uy)) = direction {
            let proj = dx * ux + dy * uy;
            dx = proj * ux;
            dy = proj * uy;
        }
        let prior = self.sigma_xy().powi(2);
        let s_xy = (prior + sigma_xy * sigma_xy).sqrt();
        let s_yaw = (self.var_yaw + sigma_yaw * sigma_yaw).sqrt();
        if dx.hypot(dy) > gate_sigma * s_xy + 0.01 || dyaw.abs() > gate_sigma * s_yaw + 0.02 {
            self.fix_rejections += 1;
            return false;
        }
        let k_xy = prior / (prior + sigma_xy * sigma_xy);
        let k_yaw = self.var_yaw / (self.var_yaw + sigma_yaw * sigma_yaw);
        self.x += k_xy * dx;
        self.y += k_xy * dy;
        self.yaw = wrap(self.yaw + k_yaw * dyaw);
        let mut posterior = prior * (1.0 - k_xy);
        if direction.is_some() {
            posterior = 0.5 * (posterior + prior);
        }
        self.sys_xy = posterior.sqrt().max(self.cfg.fix_sigma_floor_m);
        self.var_xy = 0.0;
        self.var_yaw *= 1.0 - k_yaw;
        self.fixes += 1;
        self.push_history();
        true
    }

    // -- queries -----------------------------------------------------------------------------------------------------
    pub fn sigma_xy(&self) -> f64 {
        (self.sys_xy * self.sys_xy + self.var_xy).sqrt()
    }

    pub fn pose(&self) -> Pose2D {
        Pose2D::new(self.x, self.y, self.yaw)
    }

    pub fn pose_at(&self, t: f64) -> Option<Pose2D> {
        let h = &self.history;
        let last = *h.back()?;
        if t >= last.0 {
            // Extrapolate briefly with the current velocity.
            let dt = (t - last.0).min(0.2);
            let (s, c) = self.yaw.sin_cos();
            return Some(Pose2D::new(self.x + (c * self.vx - s * self.vy) * dt, self.y + (s * self.vx + c * self.vy) * dt, self.yaw + self.wz * dt));
        }
        let first = h[0];
        if t <= first.0 {
            return Some(Pose2D::new(first.1, first.2, first.3));
        }
        let (mut lo, mut hi) = (0, h.len() - 1);
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if h[mid].0 <= t {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let (t0, x0, y0, a0) = h[lo];
        let (t1, x1, y1, a1) = h[hi];
        let a = if t1 == t0 { 0.0 } else { (t - t0) / (t1 - t0) };
        Some(Pose2D::new(x0 + a * (x1 - x0), y0 + a * (y1 - y0), a0 + a * wrap(a1 - a0)))
    }

    pub fn snapshot(&self) -> EstimateSnapshot {
        let (sxy, syaw) = (self.sigma_xy(), self.var_yaw.sqrt());
        let cfg = &self.cfg;
        let confidence = if sxy <= cfg.good_xy && syaw <= cfg.good_yaw {
            Confidence::Good
        } else if sxy <= cfg.degraded_xy && syaw <= cfg.degraded_yaw {
            Confidence::Degraded
        } else {
            Confidence::Lost
        };
        EstimateSnapshot { time_s: self.time, pose: self.pose(), sigma_xy: sxy, sigma_yaw: syaw, confidence }
    }
}

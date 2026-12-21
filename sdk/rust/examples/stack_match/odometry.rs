//! Mecanum wheel odometry and gyro heading (ports of `autonomy/odometry.py` and `autonomy/imu.py`).

use std::collections::HashMap;
use std::f64::consts::PI;

use match_sdk::contracts::{ImuSample, WheelEncoderSample};
use serde_json::Value;

pub const WHEELS: [&str; 4] = ["front_left", "rear_left", "front_right", "rear_right"];

#[derive(Debug, Clone, Copy)]
pub struct WheelGeometry {
    pub radius_m: f64,
    pub half_track_m: f64,
    pub half_wheelbase_m: f64,
}

impl WheelGeometry {
    pub fn lever_m(&self) -> f64 {
        self.half_track_m + self.half_wheelbase_m
    }

    pub fn from_configuration(configuration: &Value) -> Self {
        let physical = &configuration["physical_provisional"];
        let get = |key: &str, default: f64| physical.get(key).and_then(Value::as_f64).unwrap_or(default);
        Self {
            radius_m: get("wheel_radius_m", 0.042),
            half_track_m: get("wheel_half_track_m", 0.1215),
            half_wheelbase_m: get("wheel_half_wheelbase_m", 0.092),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct OdometryIncrement {
    pub time_s: f64,
    pub dt_s: f64,
    pub dx_m: f64,
    pub dy_m: f64,
    pub dyaw_rad: f64,
    pub vx_m_s: f64,
    pub vy_m_s: f64,
    pub residual_m_s: f64,
}

pub struct MecanumOdometry {
    pub geometry: WheelGeometry,
    last_ticks: Option<HashMap<String, i64>>,
    last_time: f64,
    last_sequence: u64,
    pub samples: u64,
    pub gaps: u64,
    pub rejected: u64,
}

impl MecanumOdometry {
    pub fn new(geometry: WheelGeometry) -> Self {
        Self { geometry, last_ticks: None, last_time: 0.0, last_sequence: 0, samples: 0, gaps: 0, rejected: 0 }
    }

    pub fn update(&mut self, sample: &WheelEncoderSample) -> Option<OdometryIncrement> {
        let mut ids: Vec<&str> = sample.wheel_ids.iter().map(String::as_str).collect();
        ids.sort_unstable();
        let mut expected = WHEELS.to_vec();
        expected.sort_unstable();
        ids.dedup();
        if ids != expected {
            self.rejected += 1;
            return None;
        }
        let ticks: HashMap<String, i64> = sample.wheel_ids.iter().cloned().zip(sample.cumulative_ticks.iter().copied()).collect();
        let t = sample.metadata.acquisition_time_s;
        let seq = sample.metadata.sequence;
        let Some(last) = self.last_ticks.as_ref() else {
            self.last_ticks = Some(ticks);
            self.last_time = t;
            self.last_sequence = seq;
            return None;
        };
        let dt = t - self.last_time;
        if dt <= 0.0 {
            self.rejected += 1;
            return None;
        }
        if seq != self.last_sequence + 1 {
            self.gaps += 1;
        }
        let k = 2.0 * PI * self.geometry.radius_m / sample.ticks_per_revolution as f64;
        let d = |w: &str| (ticks[w] - last[w]) as f64 * k;
        let (fl, rl, fr, rr) = (d("front_left"), d("rear_left"), d("front_right"), d("rear_right"));
        let dx = (fl + rl + fr + rr) / 4.0;
        let dy = (-fl + rl + fr - rr) / 4.0;
        let dyaw = (-fl - rl + fr + rr) / (4.0 * self.geometry.lever_m());
        let residual = (fl - rl + fr - rr) / 4.0;
        self.last_ticks = Some(ticks);
        self.last_time = t;
        self.last_sequence = seq;
        self.samples += 1;
        Some(OdometryIncrement { time_s: t, dt_s: dt, dx_m: dx, dy_m: dy, dyaw_rad: dyaw, vx_m_s: dx / dt, vy_m_s: dy / dt, residual_m_s: residual / dt })
    }
}

/// Midpoint integration of a body increment.
pub fn integrate(pose: (f64, f64, f64), inc: &OdometryIncrement, heading_increment: Option<f64>) -> (f64, f64, f64) {
    let (x, y, yaw) = pose;
    let dyaw = heading_increment.unwrap_or(inc.dyaw_rad);
    let (s, c) = (yaw + dyaw / 2.0).sin_cos();
    (x + c * inc.dx_m - s * inc.dy_m, y + s * inc.dx_m + c * inc.dy_m, yaw + dyaw)
}

// -- gyro ----------------------------------------------------------------------------------------------------------

type Mat3 = [[f64; 3]; 3];

fn mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for (i, row) in out.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    out
}

fn rot(roll: f64, pitch: f64, yaw: f64) -> Mat3 {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    let rx = [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]];
    let ry = [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]];
    let rz = [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]];
    mul(&mul(&rx, &ry), &rz)
}

#[derive(Debug, Clone, Copy)]
pub struct GyroIncrement {
    pub time_s: f64,
    pub dt_s: f64,
    pub dyaw_rad: f64,
    pub gap: bool,
}

/// Gyroscope heading integration with stationary bias estimation.
pub struct GyroHeading {
    base_from_imu: Mat3,
    max_dt_s: f64,
    pub bias: f64,
    pub bias_samples: u64,
    bias_sum: f64,
    last_time: Option<f64>,
    last_sequence: u64,
    last_rate: f64,
    pub gaps: u64,
    pub samples: u64,
}

impl GyroHeading {
    pub fn new(mount: &Value) -> Self {
        let rpy: Vec<f64> = mount
            .get("rpy_rad")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_f64).collect())
            .filter(|v: &Vec<f64>| v.len() == 3)
            .unwrap_or_else(|| vec![0.0; 3]);
        Self {
            base_from_imu: rot(rpy[0], rpy[1], rpy[2]),
            max_dt_s: 0.1,
            bias: 0.0,
            bias_samples: 0,
            bias_sum: 0.0,
            last_time: None,
            last_sequence: 0,
            last_rate: 0.0,
            gaps: 0,
            samples: 0,
        }
    }

    pub fn yaw_rate(&self, sample: &ImuSample) -> f64 {
        let w = sample.angular_velocity_rad_s;
        let row = self.base_from_imu[2];
        row[0] * w[0] + row[1] * w[1] + row[2] * w[2]
    }

    pub fn observe_stationary(&mut self, sample: &ImuSample) {
        self.bias_sum += self.yaw_rate(sample);
        self.bias_samples += 1;
        self.bias = self.bias_sum / self.bias_samples as f64;
    }

    pub fn update(&mut self, sample: &ImuSample) -> Option<GyroIncrement> {
        let t = sample.metadata.acquisition_time_s;
        let seq = sample.metadata.sequence;
        let rate = self.yaw_rate(sample) - self.bias;
        let Some(last_time) = self.last_time else {
            self.last_time = Some(t);
            self.last_sequence = seq;
            self.last_rate = rate;
            return None;
        };
        let dt = t - last_time;
        if dt <= 0.0 {
            return None;
        }
        let gap = seq != self.last_sequence + 1;
        if gap {
            self.gaps += 1;
        }
        let dyaw = 0.5 * (rate + self.last_rate) * dt;
        self.last_time = Some(t);
        self.last_sequence = seq;
        self.last_rate = rate;
        self.samples += 1;
        Some(GyroIncrement { time_s: t, dt_s: dt, dyaw_rad: dyaw, gap: gap || dt > self.max_dt_s })
    }
}

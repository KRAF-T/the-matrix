//! Run configuration: the same JSON files as the Python program (`autonomy/configs/*.json`, with `extends`).
//!
//! Only the keys the whole-stack strategy uses are typed; unknown keys in `strategy`, `plan`, `estimator` and
//! `lidar` are refused, as `autonomy.config._dataclass_from` does.

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::path::Path;

use serde::Deserialize;
use serde_json::Value;

use crate::estimator::EstimatorConfig;
use crate::lidar::LidarConfig;

#[derive(Debug, Clone, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct StrategyConfig {
    pub quarries: Vec<String>,
    pub drop_zone: String,
    pub arrival_pose: (f64, f64, f64),
    pub departure_backoff_m: f64,
    pub observe_distance_m: f64,
    pub align_distance_m: f64,
    pub grasp_distance_m: f64,
    pub backoff_distance_m: f64,
    pub observe_window_s: f64,
    pub align_window_s: f64,
    pub align_lateral_tol_m: f64,
    pub align_yaw_tol_rad: f64,
    pub align_distance_tol_m: f64,
    pub vision_yaw_sigma_rad: f64,
    pub quarry_yaw_sigma_rad: f64,
    pub stone_moved_yaw_rad: f64,
    pub max_align_iterations: u32,
    pub max_grasp_attempts: u32,
    pub max_observation_retries: u32,
    pub quarry_gate_m: f64,
    pub grasp_policy: String,
    pub return_time_s: f64,
    pub final_stop_time_s: f64,
    pub gyro_bias_window_s: f64,
    pub encoder_stale_s: f64,
    pub imu_stale_s: f64,
    pub camera_stale_s: f64,
    pub blind_wait_s: f64,
    pub stale_abort_s: f64,
    pub obstacle_abort_s: f64,
    pub localization_wait_s: f64,
    pub range_final_mode: String,
    pub timeouts: BTreeMap<String, f64>,
}

impl Default for StrategyConfig {
    fn default() -> Self {
        let timeouts = [
            ("INIT", 3.0),
            ("DEPARTURE", 12.0),
            ("TARGET_SELECTION", 12.0),
            ("APPROACH", 12.0),
            ("ALIGNMENT", 18.0),
            ("GRASP", 4.0),
            ("LIFT", 5.0),
            ("TRANSPORT", 15.0),
            ("RELEASE", 8.0),
            ("RETURN", 20.0),
        ];
        Self {
            quarries: vec!["q_center_front".into()],
            drop_zone: "wall_centre".into(),
            arrival_pose: (0.0, 1.32, -PI / 2.0),
            departure_backoff_m: 0.16,
            observe_distance_m: 0.55,
            align_distance_m: 0.40,
            grasp_distance_m: crate::field::GRIPPER_REACH_M,
            backoff_distance_m: 0.45,
            observe_window_s: 0.6,
            align_window_s: 0.45,
            align_lateral_tol_m: 0.0015,
            align_yaw_tol_rad: 1.5f64.to_radians(),
            align_distance_tol_m: 0.01,
            vision_yaw_sigma_rad: 3.0f64.to_radians(),
            quarry_yaw_sigma_rad: 0.5f64.to_radians(),
            stone_moved_yaw_rad: 10.0f64.to_radians(),
            max_align_iterations: 5,
            max_grasp_attempts: 2,
            max_observation_retries: 2,
            quarry_gate_m: 0.25,
            grasp_policy: "simulated_holding".into(),
            return_time_s: 78.0,
            final_stop_time_s: 98.0,
            gyro_bias_window_s: 0.5,
            encoder_stale_s: 0.25,
            imu_stale_s: 0.25,
            camera_stale_s: 0.6,
            blind_wait_s: 15.0,
            stale_abort_s: 2.0,
            obstacle_abort_s: 8.0,
            localization_wait_s: 3.0,
            range_final_mode: "off".into(),
            timeouts: timeouts.iter().map(|&(k, v)| (k.to_string(), v)).collect(),
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Cycle {
    pub quarry: String,
    pub zone: String,
    /// Ignored by the whole-stack plan (one trip per stack), accepted for compatibility with `PlanConfig`.
    #[serde(default)]
    #[allow(dead_code)]
    pub stones: Option<u32>,
}

/// `StackPlanConfig` (with the `PlanConfig` fields it inherits).
#[derive(Debug, Clone, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PlanConfig {
    pub cycles: Vec<Cycle>,
    pub stone_cycle_s: f64,
    pub first_stone_extra_s: f64,
    pub return_speed_m_s: f64,
    pub return_fixed_s: f64,
    pub start_deadline_s: f64,
    pub robot_radius_m: f64,
    pub border_margin_m: f64,
    pub carry_speed_m_s: f64,
    pub carry_turn_rad_s: f64,
    pub release_backoff_m: f64,
    pub max_job_skips: u32,
    pub replan_period_s: f64,
    pub track_clearance_m: f64,
    pub fast_followup: bool,
    pub travel_speed_m_s: f64,
    pub travel_accel_m_s2: f64,
    pub travel_k_pos: f64,
    pub travel_turn_rad_s: f64,
    pub travel_turn_accel_rad_s2: f64,
    pub carry_accel_m_s2: f64,
    pub carry_k_pos: f64,
    pub lift_tolerance_m: f64,
    pub rate_adaptation: bool,
    pub reference_period_s: f64,
    pub gain_period_product: f64,
    pub turn_clearance_m: f64,
    pub turn_search_m: f64,
    pub pose_margin_m: f64,
    pub route_clear_radius_m: f64,
    pub tight_speed_m_s: f64,
}

impl Default for PlanConfig {
    fn default() -> Self {
        let cycle = |q: &str, z: &str| Cycle { quarry: q.into(), zone: z.into(), stones: None };
        Self {
            // Outer stacks first: the observation pose of an outer quarry is ~0.17 m from the diagonal wall.
            cycles: vec![
                cycle("q_-1.080_back", "wall_back"),
                cycle("q_-0.465_back", "wall_diag_back"),
                cycle("q_-1.080_front", "wall_front"),
                cycle("q_-0.465_front", "wall_diag_front"),
                cycle("q_center_back", "wall_centre"),
            ],
            stone_cycle_s: 22.0,
            first_stone_extra_s: 0.0,
            return_speed_m_s: 0.8,
            return_fixed_s: 3.0,
            start_deadline_s: 96.0,
            robot_radius_m: 0.28,
            border_margin_m: 0.17,
            carry_speed_m_s: 1.2,
            carry_turn_rad_s: 1.5,
            release_backoff_m: 0.20,
            max_job_skips: 2,
            replan_period_s: 0.4,
            track_clearance_m: 0.15,
            fast_followup: false,
            travel_speed_m_s: 1.2,
            travel_accel_m_s2: 2.5,
            travel_k_pos: 5.0,
            travel_turn_rad_s: 2.5,
            travel_turn_accel_rad_s2: 6.0,
            carry_accel_m_s2: 1.8,
            carry_k_pos: 4.0,
            lift_tolerance_m: 0.002,
            rate_adaptation: false,
            reference_period_s: 0.075,
            gain_period_product: 0.4,
            turn_clearance_m: 0.40,
            turn_search_m: 0.45,
            pose_margin_m: 0.20,
            route_clear_radius_m: 0.10,
            tight_speed_m_s: 0.5,
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ControllerConfig {
    pub tick_s: f64,
    pub estimate_log_period_s: f64,
    pub beacon_cameras: Vec<String>,
    pub beacon_period_s: f64,
    pub observation_memory_s: f64,
    pub lidar_landmarks: bool,
}

impl Default for ControllerConfig {
    fn default() -> Self {
        Self { tick_s: 0.02, estimate_log_period_s: 0.05, beacon_cameras: Vec::new(), beacon_period_s: 0.2, observation_memory_s: 1.5, lidar_landmarks: true }
    }
}

pub struct RunConfig {
    pub strategy: StrategyConfig,
    pub plan: PlanConfig,
    pub estimator: EstimatorConfig,
    pub lidar: LidarConfig,
    pub controller: ControllerConfig,
    /// Scale of the bridge commands (simulator `robot_max_speed_m_s` / `robot_max_turn_rad_s`).
    pub bridge_limits: (f64, f64),
}

/// `autonomy.config.load_run_config`: `extends` chains, dictionaries merged one level deep.
fn load_json(path: &Path) -> Result<Value, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut cfg: Value = serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
    let obj = cfg.as_object_mut().ok_or_else(|| format!("{}: not a JSON object", path.display()))?;
    let Some(base) = obj.remove("extends") else { return Ok(cfg) };
    let base = base.as_str().ok_or("extends must be a file name")?;
    let mut parent = load_json(&path.parent().unwrap_or(Path::new(".")).join(base))?;
    let pobj = parent.as_object_mut().expect("object");
    for (key, value) in obj.iter() {
        match (value, pobj.get_mut(key)) {
            (Value::Object(child), Some(Value::Object(p))) => {
                for (k, v) in child {
                    p.insert(k.clone(), v.clone());
                }
            }
            _ => {
                pobj.insert(key.clone(), value.clone());
            }
        }
    }
    Ok(parent)
}

fn section<T: for<'de> Deserialize<'de> + Default>(cfg: &Value, key: &str) -> Result<T, String> {
    match cfg.get(key) {
        None | Some(Value::Null) => Ok(T::default()),
        Some(v) => serde_json::from_value(v.clone()).map_err(|e| format!("{key}: {e}")),
    }
}

impl RunConfig {
    pub fn load(path: Option<&Path>) -> Result<Self, String> {
        let cfg = match path {
            Some(p) => load_json(p)?,
            None => Value::Object(Default::default()),
        };
        if let Some(kind) = cfg.get("strategy_class").and_then(Value::as_str) {
            if kind != "stack" {
                return Err(format!("strategy_class {kind:?}: this program only plays the whole-stack strategy (\"stack\")"));
            }
        }
        let sim = &cfg["simulator"]["overrides"]["simulation"];
        let bridge_limits = (
            sim.get("robot_max_speed_m_s").and_then(Value::as_f64).unwrap_or(0.35),
            sim.get("robot_max_turn_rad_s").and_then(Value::as_f64).unwrap_or(1.6),
        );
        Ok(Self {
            strategy: section(&cfg, "strategy")?,
            plan: section(&cfg, "plan")?,
            estimator: section(&cfg, "estimator")?,
            lidar: section(&cfg, "lidar")?,
            controller: section(&cfg, "controller")?,
            bridge_limits,
        })
    }
}

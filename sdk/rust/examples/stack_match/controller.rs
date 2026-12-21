//! Runtime loop: sensors -> estimation/perception -> strategy -> actuation (port of `autonomy/controller.py`).
//!
//! Inputs are the SDK sensor feed, the camera calibrations, the run configuration (static field map, known start
//! pose) and the robot facade (actuation, match clock, actuator feedback). No ground truth is reachable from here.

use std::collections::{BTreeMap, HashMap, VecDeque};
use std::f64::consts::PI;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use match_sdk::contracts::CameraFrame;
use match_sdk::vision::{
    stone_hypotheses, view_obstructed, BeaconLocalizer, MarkerDetector, StoneObservation, ROBOT_TAG_SIZE_M, STONE_MARKER_ID,
    STONE_MARKER_SIZE_M,
};
use match_sdk::{CameraCalibration, Measurement, Measurements, Team};
use serde_json::json;

use crate::config::{ControllerConfig, RunConfig};
use crate::control::BodyCommand;
use crate::estimator::StateEstimator;
use crate::field::{team_landmarks, YELLOW_START_POSE};
use crate::geometry::wrap;
use crate::interface::{GripperSequencer, RobotInterface};
use crate::lidar::{LandmarkLocalizer, LidarPerception};
use crate::log::Log;
use crate::odometry::{GyroHeading, MecanumOdometry, WheelGeometry};
use crate::strategy::{Context, StackStrategy, State};

/// Consume the sensor feed on a thread and hand items to the controller (`acquisition.SensorPump`).
struct SensorPump {
    queue: Arc<Mutex<VecDeque<Measurement>>>,
    dropped: Arc<AtomicU64>,
    error: Arc<Mutex<Option<String>>>,
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

const PUMP_MAX: usize = 20000;

impl SensorPump {
    fn start(measurements: Measurements) -> std::io::Result<Self> {
        let queue = Arc::new(Mutex::new(VecDeque::new()));
        let dropped = Arc::new(AtomicU64::new(0));
        let error = Arc::new(Mutex::new(None));
        let stop = Arc::new(AtomicBool::new(false));
        let (q, d, e, s) = (queue.clone(), dropped.clone(), error.clone(), stop.clone());
        let handle = std::thread::Builder::new().name("sensor-pump".into()).spawn(move || {
            for item in measurements {
                if s.load(Ordering::SeqCst) {
                    break;
                }
                match item {
                    Ok(m) => {
                        let mut q = q.lock().unwrap_or_else(|p| p.into_inner());
                        if q.len() < PUMP_MAX {
                            q.push_back(m);
                        } else {
                            d.fetch_add(1, Ordering::SeqCst);
                        }
                    }
                    Err(err) => {
                        *e.lock().unwrap_or_else(|p| p.into_inner()) = Some(err.to_string());
                        break;
                    }
                }
            }
        })?;
        Ok(Self { queue, dropped, error, stop, handle: Some(handle) })
    }

    fn drain(&self, limit: usize) -> Vec<Measurement> {
        let mut q = self.queue.lock().unwrap_or_else(|p| p.into_inner());
        let n = q.len().min(limit);
        q.drain(..n).collect()
    }

    fn error(&self) -> Option<String> {
        self.error.lock().unwrap_or_else(|p| p.into_inner()).clone()
    }
}

pub struct Controller {
    robot: Rc<RobotInterface>,
    team: Team,
    calibrations: BTreeMap<String, CameraCalibration>,
    log: Log,
    cfg: ControllerConfig,
    estimator: StateEstimator,
    lidar: LidarPerception,
    landmarks: LandmarkLocalizer,
    detector: MarkerDetector,
    beacon: BeaconLocalizer,
    gripper: GripperSequencer,
    pub strategy: StackStrategy,
    observations: VecDeque<StoneObservation>,
    robot_camera_time: Option<f64>,
    camera_obstructed: bool,
    last_beacon: HashMap<String, f64>,
    match_time: f64,
    stationary_bias: bool,
    last_stationary: Option<bool>,
    pub counts: BTreeMap<&'static str, u64>,
    pub ticks: u64,
    pub tick_total_s: f64,
    pub tick_max_s: f64,
    pub pump_dropped: u64,
}

impl Controller {
    pub fn new(robot: Rc<RobotInterface>, run: RunConfig, log: Log) -> match_sdk::Result<Self> {
        let team = robot.robot.team();
        let calibrations = robot.robot.camera_calibrations().clone();
        let odometry = MecanumOdometry::new(WheelGeometry::from_configuration(robot.robot.configuration()));
        let gyro = GyroHeading::new(robot.robot.imu_mount());
        let estimator = StateEstimator::new(YELLOW_START_POSE, odometry, gyro, run.estimator);
        let beacon = BeaconLocalizer::new(robot.robot.marker_id() as i32);
        let gripper = GripperSequencer::new(robot.clone(), log.clone());
        Ok(Self {
            team,
            calibrations,
            cfg: run.controller,
            estimator,
            lidar: LidarPerception::new(run.lidar),
            landmarks: LandmarkLocalizer::new(team_landmarks(team)),
            detector: MarkerDetector::new()?,
            beacon,
            gripper,
            strategy: StackStrategy::new(run.strategy, run.plan, log.clone()),
            observations: VecDeque::new(),
            robot_camera_time: None,
            camera_obstructed: false,
            last_beacon: HashMap::new(),
            match_time: 0.0,
            stationary_bias: true,
            last_stationary: None,
            counts: BTreeMap::new(),
            ticks: 0,
            tick_total_s: 0.0,
            tick_max_s: 0.0,
            pump_dropped: 0,
            robot,
            log,
        })
    }

    // -- per-measurement processing ----------------------------------------------------------------------------------
    fn handle(&mut self, item: Measurement) {
        *self.counts.entry(item.kind()).or_insert(0) += 1;
        match item {
            Measurement::Encoders(s) => self.estimator.on_encoders(&s),
            Measurement::Imu(s) => {
                if self.strategy.state == State::Init && self.stationary_bias {
                    self.estimator.gyro.observe_stationary(&s);
                }
                self.estimator.on_imu(&s);
            }
            Measurement::Lidar(scan) => {
                let estimator = &self.estimator;
                let pose_at = |t: f64| estimator.pose_at(t).expect("estimator history");
                let clusters = self.lidar.process(&scan, &pose_at);
                let t = scan.metadata.acquisition_time_s;
                if self.cfg.lidar_landmarks && self.strategy.state != State::Init {
                    let pose = pose_at(t);
                    let sigma_yaw = self.estimator.var_yaw.sqrt();
                    if let Some(fix) = self.landmarks.correction(&self.lidar.outside_clusters, &pose, self.estimator.sigma_xy(), t, sigma_yaw) {
                        let accepted = self.estimator.apply_absolute(t, fix.x, fix.y, fix.yaw, fix.sigma_xy, fix.sigma_yaw, fix.direction);
                        self.log.event(
                            "landmark_fix",
                            json!({"t": t, "accepted": accepted, "prior": pose.as_list(), "x": fix.x, "y": fix.y, "yaw": fix.yaw,
                                   "landmarks": fix.landmarks, "residual_m": fix.residual_m, "direction": fix.direction}),
                        );
                    }
                }
                if self.log.enabled() {
                    let confirmed: Vec<_> = self.lidar.confirmed().iter().map(|tr| json!({"id": tr.track_id, "x": tr.x, "y": tr.y, "r": tr.radius})).collect();
                    self.log.event("lidar", json!({"t": t, "seq": scan.metadata.sequence, "clusters": clusters, "confirmed": confirmed, "points": self.lidar.last_points}));
                }
            }
            Measurement::Camera(frame) => {
                if let Err(e) = self.camera(&frame) {
                    *self.counts.entry("camera_error").or_insert(0) += 1;
                    self.log.event("camera_error", json!({"t": frame.metadata.acquisition_time_s, "error": e.to_string()}));
                }
            }
        }
    }

    fn camera(&mut self, frame: &CameraFrame) -> match_sdk::Result<()> {
        let Some(cal) = self.calibrations.get(&frame.camera_id) else {
            *self.counts.entry("camera_invalid").or_insert(0) += 1;
            return Ok(());
        };
        if !frame.metadata.valid {
            *self.counts.entry("camera_invalid").or_insert(0) += 1;
            return Ok(());
        }
        let t = frame.metadata.acquisition_time_s;
        if frame.camera_id == "robot" {
            let gray = self.detector.decode(&frame.image)?;
            let obstructed = view_obstructed(&gray, 6.0)?;
            if obstructed != self.camera_obstructed {
                self.log.event(if obstructed { "camera_obstructed" } else { "camera_clear" }, json!({"t": t}));
                self.camera_obstructed = obstructed;
            }
            let dets = self.detector.detect(&gray, cal, &HashMap::from([(STONE_MARKER_ID, STONE_MARKER_SIZE_M)]))?;
            let mut accepted = 0;
            for d in &dets {
                if let Some(o) = stone_hypotheses(d, cal, &frame.camera_id, t, 2.0, 1.5, Some(&mut self.detector.stats))? {
                    accepted += 1;
                    self.observations.push_back(o);
                }
            }
            self.robot_camera_time = Some(t);
            while self.observations.front().is_some_and(|o| o.time_s < t - self.cfg.observation_memory_s) {
                self.observations.pop_front();
            }
            self.log.event("vision", json!({"t": t, "camera": "robot", "seq": frame.metadata.sequence, "detections": dets.len(), "accepted": accepted}));
        } else if self.cfg.beacon_cameras.contains(&frame.camera_id) {
            let last = self.last_beacon.get(&frame.camera_id).copied().unwrap_or(-1e9);
            if t - last < self.cfg.beacon_period_s {
                return Ok(());
            }
            self.last_beacon.insert(frame.camera_id.clone(), t);
            let gray = self.detector.decode(&frame.image)?;
            let tag = self.beacon.tag_id;
            let dets = self.detector.detect(&gray, cal, &HashMap::from([(tag, ROBOT_TAG_SIZE_M)]))?;
            for d in &dets {
                let Some(fix) = self.beacon.estimate(d, cal)? else { continue };
                // World-frame fix into the team frame (a rotation by pi for blue).
                let (x, y, yaw) = if self.team == Team::Blue { (-fix.x, -fix.y, wrap(fix.yaw + PI)) } else { (fix.x, fix.y, fix.yaw) };
                let accepted = self.estimator.apply_absolute(t, x, y, yaw, fix.sigma_xy, fix.sigma_yaw, None);
                self.log.event("beacon", json!({"t": t, "camera": frame.camera_id, "accepted": accepted, "x": x, "y": y, "yaw": yaw}));
            }
        }
        Ok(())
    }

    // -- main loop -------------------------------------------------------------------------------------------------
    pub fn run(&mut self, max_wall_s: f64, start_timeout: Duration) -> match_sdk::Result<()> {
        let pump = SensorPump::start(self.robot.robot.measurements()?)?;
        let out = self.run_loop(&pump, max_wall_s, start_timeout);
        let _ = self.robot.stop();
        pump.stop.store(true, Ordering::SeqCst);
        self.robot.robot.sensor_source().close();
        self.pump_dropped = pump.dropped.load(Ordering::SeqCst);
        if let Some(mut pump) = Some(pump) {
            if let Some(h) = pump.handle.take() {
                let _ = h.join();
            }
        }
        self.log.flush();
        out
    }

    fn run_loop(&mut self, pump: &SensorPump, max_wall_s: f64, start_timeout: Duration) -> match_sdk::Result<()> {
        self.robot.start()?;
        self.robot.wait_started(start_timeout)?;
        if let Ok((offset, bound)) = self.robot.robot.clock_offset(5) {
            self.log.event("clock_offset", json!({"t": 0.0, "offset_s": offset, "bound_s": bound}));
        }
        self.log.event("start", json!({"t": 0.0}));
        let wall0 = Instant::now();
        let mut next_log = 0.0;
        let tick = Duration::from_secs_f64(self.cfg.tick_s);
        loop {
            let tick0 = Instant::now();
            if let Some(err) = pump.error() {
                self.log.event("sensor_source_error", json!({"t": self.match_time, "error": err}));
                return Err(match_sdk::Error::SensorFeed(err));
            }
            let mut items = pump.drain(5000);
            items.sort_by(|a, b| a.metadata().acquisition_time_s.total_cmp(&b.metadata().acquisition_time_s));
            let n = items.len();
            for item in items {
                self.handle(item);
            }
            self.estimator.flush(self.match_time);
            // The previous drive/stop response carries the match clock and actuator feedback.
            let clock = match self.robot.last_clock() {
                Some(c) => c,
                None => self.robot.status()?,
            };
            self.match_time = clock.time_s;
            if clock.ended {
                self.log.event("match_ended", json!({"t": clock.time_s}));
                break;
            }
            let snap = self.estimator.snapshot();
            let previous_state = self.strategy.state;
            let command = {
                let mut ctx = Context {
                    t: self.match_time,
                    estimate: snap,
                    estimator: &self.estimator,
                    stone_observations: self.observations.make_contiguous(),
                    robot_camera_time: self.robot_camera_time,
                    last_encoder_time: self.estimator.last_encoder_time,
                    last_imu_time: self.estimator.last_imu_time,
                    lidar: &self.lidar,
                    gripper: &mut self.gripper,
                    camera_obstructed: self.camera_obstructed,
                };
                self.strategy.step(&mut ctx)
            };
            if previous_state == State::Init && self.strategy.state != State::Init {
                self.stationary_bias = false;
                self.log.event("gyro_bias", json!({"t": self.match_time, "bias": self.estimator.gyro.bias, "samples": self.estimator.gyro.bias_samples}));
            }
            let (f, r, w) = command.normalised();
            let stationary = command.is_zero();
            if self.last_stationary != Some(stationary) {
                self.log.event("command", json!({"t": self.match_time, "stationary": stationary}));
                self.last_stationary = Some(stationary);
            }
            self.estimator.set_commanded_stationary(stationary, self.match_time);
            let sent = if stationary { self.robot.stop() } else { self.robot.drive(f, r, w) };
            if let Err(e) = sent {
                self.log.event("bridge_error", json!({"t": self.match_time, "error": e.to_string()}));
            }
            if self.match_time >= next_log {
                self.log_estimate(&snap, &command, n);
                next_log = self.match_time + self.cfg.estimate_log_period_s;
            }
            let busy = tick0.elapsed();
            self.ticks += 1;
            self.tick_total_s += busy.as_secs_f64();
            self.tick_max_s = self.tick_max_s.max(busy.as_secs_f64());
            if wall0.elapsed().as_secs_f64() > max_wall_s {
                self.log.event("wall_timeout", json!({"t": self.match_time}));
                break;
            }
            if let Some(rest) = tick.checked_sub(busy) {
                std::thread::sleep(rest);
            }
        }
        Ok(())
    }

    fn log_estimate(&self, snap: &crate::estimator::EstimateSnapshot, command: &BodyCommand, items: usize) {
        if !self.log.enabled() {
            return;
        }
        let fb = self.robot.gripper_feedback();
        self.log.event(
            "estimate",
            json!({"t": snap.time_s, "x": snap.pose.x, "y": snap.pose.y, "yaw": snap.pose.yaw, "sigma_xy": snap.sigma_xy,
                   "sigma_yaw": snap.sigma_yaw, "confidence": snap.confidence.as_str(), "match_t": self.match_time,
                   "state": self.strategy.state.name(), "hold": self.strategy.hold_reason, "cmd": [command.vx, command.vy, command.wz],
                   "gripper": fb.map(|g| json!({"h": g.height_m, "target": g.target_height_m, "status": g.status, "holding": g.holding})),
                   "items": items}),
        );
    }
}

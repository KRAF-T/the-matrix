//! `MatchRobot`: one controller connection per robot (counterpart of `match_sdk.client`).

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use serde_json::{Map, Value};

use crate::connection::SimulationConnection;
use crate::frames::Team;
use crate::error::{Error, Result};
use crate::sensors::SensorCache;
use crate::source::{Measurements, SensorSource};
use crate::timing::Summary;

/// Official match duration, simulation seconds.
pub const MATCH_DURATION_S: f64 = 100.0;

/// Gripper feedback. `holding` is a simulated abstraction (no hardware equivalent without a presence sensor).
#[derive(Debug, Clone, PartialEq)]
pub struct GripperState {
    pub height_m: f64,
    pub target_height_m: f64,
    pub status: String,
    pub holding: bool,
}

/// Match clock (simulation seconds), lifecycle and this robot's gripper feedback.
#[derive(Debug, Clone, PartialEq)]
pub struct MatchStatus {
    pub time_s: f64,
    pub started: bool,
    pub ended: bool,
    pub lifecycle: String,
    pub end_reason: String,
    pub gripper: GripperState,
    /// The full simulator response.
    pub raw: Value,
}

impl MatchStatus {
    /// Simulation seconds left in the official 100 s match (0 once ended).
    pub fn remaining_s(&self) -> f64 {
        if self.ended {
            0.0
        } else {
            (MATCH_DURATION_S - self.time_s).max(0.0)
        }
    }

    fn from_response(raw: Value) -> Self {
        let f = |v: &Value, k: &str| v.get(k).and_then(Value::as_f64).unwrap_or(0.0);
        let b = |v: &Value, k: &str| v.get(k).and_then(Value::as_bool).unwrap_or(false);
        let s = |v: &Value, k: &str| v.get(k).and_then(Value::as_str).unwrap_or_default().to_string();
        let g = raw.get("gripper").cloned().unwrap_or(Value::Null);
        Self {
            time_s: f(&raw, "time"),
            started: b(&raw, "started"),
            ended: b(&raw, "ended"),
            lifecycle: s(&raw, "lifecycle"),
            end_reason: s(&raw, "end_reason"),
            gripper: GripperState {
                height_m: f(&g, "height"),
                target_height_m: f(&g, "target_height"),
                status: s(&g, "status"),
                holding: b(&g, "holding"),
            },
            raw,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GripperCommand {
    Open,
    Close,
    Lift,
    LiftStack,
    Level1,
    Level2,
    Level3,
}

impl GripperCommand {
    pub fn as_str(self) -> &'static str {
        match self {
            GripperCommand::Open => "open",
            GripperCommand::Close => "close",
            GripperCommand::Lift => "lift",
            GripperCommand::LiftStack => "lift_stack",
            GripperCommand::Level1 => "level1",
            GripperCommand::Level2 => "level2",
            GripperCommand::Level3 => "level3",
        }
    }
}

impl std::str::FromStr for GripperCommand {
    type Err = Error;

    fn from_str(s: &str) -> Result<Self> {
        Ok(match s {
            "open" => GripperCommand::Open,
            "close" => GripperCommand::Close,
            "lift" => GripperCommand::Lift,
            "lift_stack" => GripperCommand::LiftStack,
            "level1" => GripperCommand::Level1,
            "level2" => GripperCommand::Level2,
            "level3" => GripperCommand::Level3,
            _ => return Err(Error::InvalidArgument("unknown gripper command".into())),
        })
    }
}

/// Enabled sensors and camera IDs from the active configuration.
#[derive(Debug, Clone, PartialEq)]
pub struct Inventory {
    pub cameras: Vec<String>,
    pub lidar: bool,
    pub imu: bool,
    pub wheel_encoders: bool,
}

/// Connection options; `None` fields use the team defaults, `token: None` reads `MATRIX_ROBOT_TOKEN`.
#[derive(Debug, Clone)]
pub struct Options {
    pub host: String,
    pub command_port: Option<u16>,
    pub camera_port: Option<u16>,
    pub timeout: Duration,
    pub token: Option<String>,
    /// Shown on the dashboard under "programme connecté"; see [`ProgramInfo`].
    pub program: ProgramInfo,
}

/// What the program says about itself to the simulator. An empty field falls back to `MATRIX_PROGRAM_NAME` /
/// `_VERSION` / `_AUTHOR`, the name to the executable's name; the language is always "Rust". What stays empty is
/// not shown.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ProgramInfo {
    pub name: String,
    pub version: String,
    pub author: String,
}

impl ProgramInfo {
    pub fn new(name: &str, version: &str, author: &str) -> Self {
        Self { name: name.into(), version: version.into(), author: author.into() }
    }

    /// The fields sent with the `identify` action, after the fallbacks.
    pub fn resolved(&self) -> Map<String, Value> {
        let pick = |given: &str, var: &str| {
            if given.is_empty() { std::env::var(var).unwrap_or_default() } else { given.to_string() }
        };
        let mut name = pick(&self.name, "MATRIX_PROGRAM_NAME");
        if name.is_empty() {
            name = std::env::current_exe()
                .ok()
                .and_then(|p| p.file_stem().map(|s| s.to_string_lossy().into_owned()))
                .unwrap_or_default();
        }
        let mut fields = Map::new();
        fields.insert("language".into(), Value::String("Rust".into()));
        fields.insert("name".into(), Value::String(name));
        fields.insert("version".into(), Value::String(pick(&self.version, "MATRIX_PROGRAM_VERSION")));
        fields.insert("author".into(), Value::String(pick(&self.author, "MATRIX_PROGRAM_AUTHOR")));
        fields
    }
}

impl Default for Options {
    fn default() -> Self {
        Self { host: "127.0.0.1".into(), command_port: None, camera_port: None, timeout: Duration::from_secs(5), token: None, program: ProgramInfo::default() }
    }
}

fn env_port(name: &str) -> Result<Option<u16>> {
    match std::env::var(name) {
        Ok(v) if !v.is_empty() => v.parse().map(Some).map_err(|_| Error::InvalidArgument(format!("{name} must be a port number"))),
        _ => Ok(None),
    }
}

impl Options {
    /// Ports from `MATRIX_COMMAND_PORT` / `MATRIX_CAMERA_PORT` when set (as given by the supervisor).
    pub fn from_env() -> Result<Self> {
        Ok(Self { command_port: env_port("MATRIX_COMMAND_PORT")?, camera_port: env_port("MATRIX_CAMERA_PORT")?, ..Self::default() })
    }
}

fn check_unit(values: &[f64], what: &str) -> Result<()> {
    if values.iter().all(|v| v.is_finite() && (-1.0..=1.0).contains(v)) {
        Ok(())
    } else {
        Err(Error::InvalidArgument(format!("{what} commands must be finite values in [-1, 1]")))
    }
}

/// One controller connection; use one instance per robot and process.
///
/// TCP ports are loopback-only. The supervisor enables team tokens by default; direct Godot launches
/// require `--controller-auth` to enable them. Dropping the robot stops its motors and disconnects.
pub struct MatchRobot {
    team: Team,
    connection: Arc<SimulationConnection>,
    source: SensorSource,
    cache: OnceLock<SensorCache>,
    last_status: Mutex<Option<MatchStatus>>,
    closed: bool,
}

impl MatchRobot {
    pub fn connect(team: Team, options: Options) -> Result<Self> {
        if options.host != "127.0.0.1" {
            return Err(Error::InvalidArgument("camera transport currently supports loopback only".into()));
        }
        let command_port = options.command_port.unwrap_or(team.default_command_port());
        let camera_port = options.camera_port.unwrap_or(team.default_camera_port());
        let connection = Arc::new(SimulationConnection::connect(&options.host, command_port, options.timeout, options.token.as_deref())?);
        let source = SensorSource::new(Arc::clone(&connection), camera_port)?;
        // Best effort: an older simulator answers "action inconnue" and the dashboard shows no details.
        let _ = connection.request("identify", options.program.resolved());
        Ok(Self { team, connection, source, cache: OnceLock::new(), last_status: Mutex::new(None), closed: false })
    }

    /// Team from `MATRIX_TEAM`, ports and token from the environment the supervisor provides.
    pub fn from_env() -> Result<Self> {
        let team = std::env::var("MATRIX_TEAM")
            .map_err(|_| Error::InvalidArgument("MATRIX_TEAM is not set".into()))?
            .parse()?;
        Self::connect(team, Options::from_env()?)
    }

    fn track(&self, response: Value) -> MatchStatus {
        let status = MatchStatus::from_response(response);
        *self.last_status.lock().unwrap_or_else(|p| p.into_inner()) = Some(status.clone());
        status
    }

    fn command(&self, action: &str, fields: Map<String, Value>) -> Result<MatchStatus> {
        Ok(self.track(self.connection.request(action, fields)?))
    }

    pub fn team(&self) -> Team {
        self.team
    }

    /// ArUco ID of this robot's identification plate (simulated assignment: yellow 6, blue 1).
    pub fn marker_id(&self) -> u32 {
        self.team.marker_id()
    }

    /// Status returned by the last command, if any.
    pub fn last_status(&self) -> Option<MatchStatus> {
        self.last_status.lock().unwrap_or_else(|p| p.into_inner()).clone()
    }

    fn identity(&self) -> &crate::connection::Identity {
        self.connection.identity().expect("calibrations fetched at connection")
    }

    /// The robot's sensor and drivetrain configuration (geometry, rates).
    pub fn configuration(&self) -> &Value {
        &self.identity().configuration
    }

    pub fn imu_mount(&self) -> &Value {
        &self.identity().imu_mount
    }

    pub fn gravity_m_s2(&self) -> Option<f64> {
        self.identity().gravity_m_s2
    }

    pub fn session_id(&self) -> &str {
        &self.identity().session_id
    }

    pub fn match_session_id(&self) -> &str {
        &self.identity().match_session_id
    }

    pub fn owner_id(&self) -> &str {
        &self.identity().owner_id
    }

    pub fn camera_calibrations(&self) -> &BTreeMap<String, crate::contracts::CameraCalibration> {
        &self.identity().calibrations
    }

    /// `(offset_s, error_bound_s)` where offset = `timing::monotonic_s()` minus the simulator's
    /// monotonic clock, so `acquisition_monotonic_us / 1e6 + offset` is an acquisition instant on our clock.
    pub fn clock_offset(&self, attempts: usize) -> Result<(f64, f64)> {
        self.connection.clock_offset(attempts)
    }

    /// Wall-time latency of the command connection, milliseconds (`rtt.<action>`, `lock_wait.<action>`).
    pub fn transport_timing(&self) -> BTreeMap<String, Summary> {
        self.connection.timing.summary()
    }

    pub fn inventory(&self) -> Inventory {
        let settings = self.configuration().get("simulation").cloned().unwrap_or(Value::Null);
        let flag = |k: &str| settings.get(k).and_then(Value::as_bool).unwrap_or(true);
        Inventory {
            cameras: self.camera_calibrations().keys().cloned().collect(),
            lidar: flag("lidar_enabled"),
            imu: flag("imu_enabled"),
            wheel_encoders: flag("encoders_enabled"),
        }
    }

    /// Start (once) and return the background `SensorCache`; do not combine with `measurements()`.
    pub fn start_sensors(&self) -> Result<&SensorCache> {
        if let Some(cache) = self.cache.get() {
            return Ok(cache);
        }
        let cache = SensorCache::start(self.source.clone())?;
        let _ = self.cache.set(cache);
        Ok(self.cache.get().expect("cache just set"))
    }

    /// Timestamped camera, LiDAR, IMU and encoder samples, once (single consumer).
    pub fn measurements(&self) -> Result<Measurements> {
        self.source.measurements()
    }

    /// The raw command connection (escape hatch for actions the typed API does not cover).
    pub fn connection(&self) -> &SimulationConnection {
        &self.connection
    }

    /// The sensor source, e.g. to read `dropped_packets()`.
    pub fn sensor_source(&self) -> &SensorSource {
        &self.source
    }

    /// Opt-in physical range, depth-map and binary-contact samples (raw JSON objects).
    pub fn experimental_hardware_samples(&self) -> Result<Vec<Value>> {
        let response = self.connection.request("hardware_samples", Map::new())?;
        let get = |k: &str| response.get(k).and_then(Value::as_str).unwrap_or_default();
        if get("hardware_owner_id") != self.team.as_str() {
            return Err(Error::Protocol("hardware sensor owner does not match robot".into()));
        }
        if get("hardware_session_id") != self.session_id() {
            return Err(Error::Protocol("hardware sensor session does not match robot".into()));
        }
        if get("hardware_match_session_id") != self.match_session_id() {
            return Err(Error::Protocol("hardware sensor match session does not match robot".into()));
        }
        let samples = response.get("hardware_samples").and_then(Value::as_array).cloned().unwrap_or_default();
        if samples.iter().any(|s| s.get("team").and_then(Value::as_str) != Some(self.team.as_str())) {
            return Err(Error::Protocol("hardware sample team does not match robot".into()));
        }
        Ok(samples)
    }

    /// Signal readiness; both controllers must signal before the clock runs.
    pub fn ready(&self) -> Result<MatchStatus> {
        self.command("start", Map::new())
    }

    /// Shared clock and lifecycle plus this robot's gripper feedback.
    pub fn status(&self) -> Result<MatchStatus> {
        self.command("status", Map::new())
    }

    /// Wait (wall clock) until the match starts; `Error::Timeout` if the other side is absent.
    pub fn wait_started(&self, timeout: Duration, poll_interval: Duration) -> Result<MatchStatus> {
        if timeout.is_zero() || poll_interval.is_zero() {
            return Err(Error::InvalidArgument("timeouts must be positive".into()));
        }
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            let status = self.status()?;
            if status.started {
                return Ok(status);
            }
            if status.ended {
                return Err(Error::Simulator("match already ended".into()));
            }
            std::thread::sleep(poll_interval.min(deadline.saturating_duration_since(Instant::now())));
        }
        Err(Error::Timeout("other controller did not become ready".into()))
    }

    /// Normalized chassis motion in [-1, 1]; renew before 0.5 simulation seconds.
    pub fn drive(&self, forward: f64, right: f64, turn: f64) -> Result<MatchStatus> {
        check_unit(&[forward, right, turn], "motion")?;
        let mut fields = Map::new();
        fields.insert("forward".into(), forward.into());
        fields.insert("right".into(), right.into());
        fields.insert("turn".into(), turn.into());
        self.command("drive", fields)
    }

    /// Command the four Mecanum motors independently, normalized to [-1, 1] of the maximum wheel speed
    /// (0.35 m/s at the rim); positive rolls the wheel forward. Replaces any `drive` command and, like
    /// it, must be renewed before 0.5 simulation seconds.
    pub fn set_wheels(&self, front_left: f64, rear_left: f64, front_right: f64, rear_right: f64) -> Result<MatchStatus> {
        check_unit(&[front_left, rear_left, front_right, rear_right], "wheel")?;
        let mut fields = Map::new();
        fields.insert("fl".into(), front_left.into());
        fields.insert("rl".into(), rear_left.into());
        fields.insert("fr".into(), front_right.into());
        fields.insert("rr".into(), rear_right.into());
        self.command("wheels", fields)
    }

    pub fn stop(&self) -> Result<MatchStatus> {
        self.command("stop", Map::new())
    }

    pub fn gripper(&self, command: GripperCommand) -> Result<MatchStatus> {
        let mut fields = Map::new();
        fields.insert("command".into(), command.as_str().into());
        self.command("gripper", fields)
    }

    /// Stop the sensors, send `stop` and disconnect. Also done on drop.
    pub fn close(&mut self) {
        if self.closed {
            return;
        }
        self.closed = true;
        match self.cache.get() {
            Some(cache) => cache.close(),
            None => self.source.close(),
        }
        self.connection.close();
    }
}

impl Drop for MatchRobot {
    fn drop(&mut self) {
        self.close();
    }
}

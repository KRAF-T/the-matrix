//! Rust controller SDK for the Eurobot match simulator.
//!
//! Same wire protocol and same behaviour as the Python `match_sdk` package (which stays the
//! reference): a Rust program and a Python program can play against each other in one match.
//!
//! ```no_run
//! use match_sdk::{GripperCommand, MatchRobot, Options, Team};
//! use std::time::Duration;
//!
//! # fn main() -> match_sdk::Result<()> {
//! let robot = MatchRobot::connect(Team::Yellow, Options::from_env()?)?;
//! let sensors = robot.start_sensors()?;
//! robot.ready()?;
//! robot.wait_started(Duration::from_secs(60), Duration::from_millis(50))?;
//! robot.gripper(GripperCommand::Level3)?;
//! robot.drive(0.2, 0.0, 0.0)?;                // renew before 0.5 simulation seconds
//! if let Some(imu) = sensors.latest_imu() {
//!     println!("yaw rate {}", imu.angular_velocity_rad_s[2]);
//! }
//! robot.stop()?;
//! # Ok(()) }
//! ```

pub mod camera_stream;
pub mod connection;
pub mod contracts;
pub mod error;
pub mod frames;
pub mod lab;
pub mod robot;
pub mod sensors;
pub mod source;
pub mod timing;
#[cfg(feature = "vision")]
pub mod vision;

pub use contracts::{CameraCalibration, CameraFrame, ImuSample, LidarScan, Measurement, Metadata, WheelEncoderSample};
pub use error::{Error, Result};
pub use frames::{team_to_world, team_yaw_to_world, world_to_team, world_yaw_to_team, Team};
pub use lab::{ContactSample, DepthFrame, LabRobot, RangeSample};
pub use robot::{GripperCommand, GripperState, Inventory, MatchRobot, MatchStatus, Options, ProgramInfo, MATCH_DURATION_S};
pub use sensors::{Latency, SensorCache};
pub use source::{Measurements, SensorSource};

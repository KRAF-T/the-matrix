//! Version 1 measurement contracts, identical to `sensor_foundations.contracts`.
//!
//! Times are seconds on the simulation (acquisition) clock, not wall time.

use serde::{Deserialize, Serialize};

use crate::error::{protocol, Result};

pub const SCHEMA_VERSION: u32 = 1;

/// Integers may reach us as `3` or `3.0` depending on the GDScript type; accept both when integral.
mod lenient {
    use serde::{de::Error, Deserialize, Deserializer};

    fn integral<E: Error>(value: &serde_json::Number) -> Result<i64, E> {
        if let Some(v) = value.as_i64() {
            return Ok(v);
        }
        match value.as_f64() {
            Some(v) if v.fract() == 0.0 && v.abs() < 9.0e15 => Ok(v as i64),
            _ => Err(E::custom(format!("expected an integer, got {value}"))),
        }
    }

    pub fn i64<'de, D: Deserializer<'de>>(d: D) -> Result<i64, D::Error> {
        integral(&serde_json::Number::deserialize(d)?)
    }

    pub fn u64<'de, D: Deserializer<'de>>(d: D) -> Result<u64, D::Error> {
        let v = i64(d)?;
        u64::try_from(v).map_err(|_| D::Error::custom("expected a non-negative integer"))
    }

    pub fn u32<'de, D: Deserializer<'de>>(d: D) -> Result<u32, D::Error> {
        let v = i64(d)?;
        u32::try_from(v).map_err(|_| D::Error::custom("integer out of range"))
    }

    pub fn opt_u64<'de, D: Deserializer<'de>>(d: D) -> Result<Option<u64>, D::Error> {
        match Option::<serde_json::Number>::deserialize(d)? {
            None => Ok(None),
            Some(n) => {
                let v = integral::<D::Error>(&n)?;
                u64::try_from(v).map(Some).map_err(|_| D::Error::custom("expected a non-negative integer"))
            }
        }
    }

    pub fn vec_i64<'de, D: Deserializer<'de>>(d: D) -> Result<Vec<i64>, D::Error> {
        Vec::<serde_json::Number>::deserialize(d)?.iter().map(integral).collect()
    }
}

fn default_true() -> bool {
    true
}

fn default_schema() -> u32 {
    SCHEMA_VERSION
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Metadata {
    pub sensor_id: String,
    #[serde(deserialize_with = "lenient::u64")]
    pub sequence: u64,
    pub acquisition_time_s: f64,
    pub frame_id: String,
    #[serde(default = "default_true")]
    pub valid: bool,
    #[serde(default = "default_schema", deserialize_with = "lenient::u32")]
    pub schema_version: u32,
    #[serde(default)]
    pub session_id: String,
    #[serde(default, deserialize_with = "lenient::opt_u64")]
    pub acquisition_monotonic_us: Option<u64>,
    /// Empty for legacy recordings; together with `owner_id` these scope `sensor_id` and `sequence`.
    #[serde(default)]
    pub match_session_id: String,
    #[serde(default)]
    pub owner_id: String,
}

impl Metadata {
    pub fn validate(&self) -> Result<()> {
        if self.schema_version != SCHEMA_VERSION {
            return protocol("unsupported schema version");
        }
        if self.sensor_id.is_empty() || self.frame_id.is_empty() || self.acquisition_time_s.is_nan() || self.acquisition_time_s < 0.0 {
            return protocol("invalid measurement metadata");
        }
        if self.match_session_id.is_empty() != self.owner_id.is_empty() {
            return protocol("match and owner identity must be supplied together");
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraCalibration {
    pub calibration_id: String,
    #[serde(deserialize_with = "lenient::u32")]
    pub width: u32,
    #[serde(deserialize_with = "lenient::u32")]
    pub height: u32,
    pub intrinsic_matrix: Vec<Vec<f64>>,
    pub distortion_model: String,
    pub distortion_coefficients: Vec<f64>,
    pub parent_frame: String,
    /// Rigid transformation from the optical frame to `parent_frame`, row-major 4x4.
    pub parent_from_optical: Vec<Vec<f64>>,
}

/// One JPEG image. Decode it with the `image` crate, `zune-jpeg` or the `opencv` crate.
#[derive(Debug, Clone, PartialEq)]
pub struct CameraFrame {
    pub metadata: Metadata,
    pub camera_id: String,
    pub encoding: String,
    pub width: u32,
    pub height: u32,
    pub calibration_id: String,
    pub image: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WheelEncoderSample {
    pub metadata: Metadata,
    pub wheel_ids: Vec<String>,
    #[serde(deserialize_with = "lenient::vec_i64")]
    pub cumulative_ticks: Vec<i64>,
    #[serde(deserialize_with = "lenient::u32")]
    pub ticks_per_revolution: u32,
}

impl WheelEncoderSample {
    pub fn validate(&self) -> Result<()> {
        self.metadata.validate()?;
        if self.ticks_per_revolution == 0 || self.wheel_ids.len() != self.cumulative_ticks.len() {
            return protocol("invalid encoder sample");
        }
        Ok(())
    }

    /// Cumulative ticks of one wheel (`front_left`, `rear_left`, `front_right`, `rear_right`).
    pub fn ticks(&self, wheel_id: &str) -> Option<i64> {
        self.wheel_ids.iter().position(|w| w == wheel_id).map(|i| self.cumulative_ticks[i])
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ImuSample {
    pub metadata: Metadata,
    pub angular_velocity_rad_s: [f64; 3],
    pub specific_force_m_s2: [f64; 3],
}

impl ImuSample {
    pub fn validate(&self) -> Result<()> {
        self.metadata.validate()?;
        if !self.angular_velocity_rad_s.iter().chain(&self.specific_force_m_s2).all(|v| v.is_finite()) {
            return protocol("invalid IMU sample");
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LidarScan {
    pub metadata: Metadata,
    #[serde(deserialize_with = "lenient::i64")]
    pub scan_id: i64,
    pub start_time_s: f64,
    pub end_time_s: f64,
    pub distances_m: Vec<f64>,
    pub angle_min_rad: f64,
    pub angle_increment_rad: f64,
    pub point_time_offsets_s: Vec<f64>,
    pub min_range_m: f64,
    pub max_range_m: f64,
    pub valid_points: Vec<bool>,
    #[serde(default)]
    pub intensity: Option<Vec<f64>>,
}

impl LidarScan {
    pub fn validate(&self) -> Result<()> {
        self.metadata.validate()?;
        let n = self.distances_m.len();
        if self.start_time_s > self.end_time_s
            || self.point_time_offsets_s.len() != n
            || self.valid_points.len() != n
            || self.intensity.as_ref().is_some_and(|i| i.len() != n)
        {
            return protocol("invalid lidar scan");
        }
        Ok(())
    }

    /// Angle of point `i`, radians, in the `lidar` frame.
    pub fn angle(&self, i: usize) -> f64 {
        self.angle_min_rad + i as f64 * self.angle_increment_rad
    }
}

/// Any sample delivered by `MatchRobot::measurements()` or kept by `SensorCache`.
#[derive(Debug, Clone, PartialEq)]
pub enum Measurement {
    Camera(CameraFrame),
    Imu(ImuSample),
    Lidar(LidarScan),
    Encoders(WheelEncoderSample),
}

impl Measurement {
    pub fn metadata(&self) -> &Metadata {
        match self {
            Measurement::Camera(s) => &s.metadata,
            Measurement::Imu(s) => &s.metadata,
            Measurement::Lidar(s) => &s.metadata,
            Measurement::Encoders(s) => &s.metadata,
        }
    }

    /// `camera`, `imu`, `lidar` or `encoders`, like `match_sdk.sensors.kind_of`.
    pub fn kind(&self) -> &'static str {
        match self {
            Measurement::Camera(_) => "camera",
            Measurement::Imu(_) => "imu",
            Measurement::Lidar(_) => "lidar",
            Measurement::Encoders(_) => "encoders",
        }
    }
}

/// Deserialize and validate one sample of a known contract type.
pub(crate) fn decode<T, F>(value: serde_json::Value, validate: F) -> Result<T>
where
    T: for<'de> Deserialize<'de>,
    F: FnOnce(&T) -> Result<()>,
{
    let sample: T = T::deserialize(value).map_err(|e| crate::Error::Protocol(format!("invalid sample: {e}")))?;
    validate(&sample)?;
    Ok(sample)
}


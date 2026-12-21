//! Background cache of the latest measurement of each sensor (counterpart of `match_sdk.sensors`).
//!
//! All times are simulation seconds from the sample metadata (acquisition time); ages are relative to
//! the newest acquisition time seen so far, so a stalled sensor is detected even if the match clock
//! keeps running (use `MatchRobot::status().time_s` for the clock).

use std::collections::{HashMap, VecDeque};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::JoinHandle;

use crate::contracts::{CameraFrame, ImuSample, LidarScan, Measurement, WheelEncoderSample};
use crate::error::{Error, Result};
use crate::source::SensorSource;
use crate::timing::monotonic_s;

const HISTORY: usize = 32;

#[derive(Default)]
struct State {
    latest: HashMap<String, Arc<Measurement>>,
    order: Vec<String>,
    times: HashMap<String, VecDeque<f64>>,
    counts: HashMap<String, u64>,
    newest: f64,
    last_sequence: HashMap<String, u64>,
    dropped: HashMap<String, u64>,
    latency: HashMap<String, (u64, f64, f64)>,
    offset_s: Option<f64>,
    error: Option<String>,
}

/// Delivery latency statistics of one sensor, wall seconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Latency {
    pub mean_s: f64,
    pub max_s: f64,
    pub n: u64,
}

pub struct SensorCache {
    state: Arc<Mutex<State>>,
    source: SensorSource,
    thread: Mutex<Option<JoinHandle<()>>>,
}

impl SensorCache {
    /// Consume `source.measurements()` on a background thread.
    pub fn start(source: SensorSource) -> Result<Self> {
        let feed = source.measurements()?;
        let state = Arc::new(Mutex::new(State::default()));
        let shared = Arc::clone(&state);
        let thread = std::thread::Builder::new().name("match-sensor-cache".into()).spawn(move || {
            for item in feed {
                let sample = match item {
                    Ok(sample) => sample,
                    Err(e) => {
                        shared.lock().unwrap_or_else(|p| p.into_inner()).error = Some(e.to_string());
                        return;
                    }
                };
                let received = monotonic_s();
                let meta = sample.metadata().clone();
                let key = meta.sensor_id.clone();
                let mut s = shared.lock().unwrap_or_else(|p| p.into_inner());
                if let Some(&previous) = s.last_sequence.get(&key) {
                    if meta.sequence > previous + 1 {
                        *s.dropped.entry(key.clone()).or_default() += meta.sequence - previous - 1;
                    }
                }
                s.last_sequence.insert(key.clone(), meta.sequence);
                if let (Some(offset), Some(us)) = (s.offset_s, meta.acquisition_monotonic_us.filter(|&us| us != 0)) {
                    let delay = received - (us as f64 / 1e6 + offset);
                    let entry = s.latency.entry(key.clone()).or_insert((0, 0.0, f64::NEG_INFINITY));
                    *entry = (entry.0 + 1, entry.1 + delay, entry.2.max(delay));
                }
                if !s.latest.contains_key(&key) {
                    s.order.push(key.clone());
                }
                s.latest.insert(key.clone(), Arc::new(sample));
                let times = s.times.entry(key.clone()).or_default();
                if times.len() == HISTORY {
                    times.pop_front();
                }
                times.push_back(meta.acquisition_time_s);
                *s.counts.entry(key).or_default() += 1;
                s.newest = s.newest.max(meta.acquisition_time_s);
            }
        })?;
        Ok(Self { state, source, thread: Mutex::new(Some(thread)) })
    }

    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|p| p.into_inner())
    }

    /// Return the error that stopped the sensor feed (disconnection, session change), if any.
    pub fn check(&self) -> Result<()> {
        match &self.lock().error {
            Some(message) => Err(Error::SensorFeed(message.clone())),
            None => Ok(()),
        }
    }

    /// Sensor IDs seen so far, in order of first sample.
    pub fn ids(&self) -> Vec<String> {
        self.lock().order.clone()
    }

    /// Most recent sample for `sensor_id` (`lidar`, `imu`, `wheel_encoders` or a camera ID).
    pub fn latest(&self, sensor_id: &str) -> Option<Arc<Measurement>> {
        self.lock().latest.get(sensor_id).cloned()
    }

    pub fn latest_imu(&self) -> Option<ImuSample> {
        match self.latest("imu")?.as_ref() {
            Measurement::Imu(s) => Some(s.clone()),
            _ => None,
        }
    }

    pub fn latest_encoders(&self) -> Option<WheelEncoderSample> {
        match self.latest("wheel_encoders")?.as_ref() {
            Measurement::Encoders(s) => Some(s.clone()),
            _ => None,
        }
    }

    pub fn latest_lidar(&self) -> Option<LidarScan> {
        match self.latest("lidar")?.as_ref() {
            Measurement::Lidar(s) => Some(s.clone()),
            _ => None,
        }
    }

    pub fn latest_camera(&self, camera_id: &str) -> Option<CameraFrame> {
        match self.latest(camera_id)?.as_ref() {
            Measurement::Camera(s) => Some(s.clone()),
            _ => None,
        }
    }

    /// Simulation seconds between the newest sample of any sensor and this sensor's latest.
    pub fn age_s(&self, sensor_id: &str) -> Option<f64> {
        let s = self.lock();
        s.latest.get(sensor_id).map(|m| (s.newest - m.metadata().acquisition_time_s).max(0.0))
    }

    /// Effective rate over the last samples, in simulation time.
    pub fn rate_hz(&self, sensor_id: &str) -> f64 {
        let s = self.lock();
        match s.times.get(sensor_id) {
            Some(t) if t.len() >= 2 && t[t.len() - 1] > t[0] => (t.len() - 1) as f64 / (t[t.len() - 1] - t[0]),
            _ => 0.0,
        }
    }

    /// Samples missing from the stream (sequence gaps).
    pub fn dropped(&self, sensor_id: &str) -> u64 {
        self.lock().dropped.get(sensor_id).copied().unwrap_or(0)
    }

    /// Enable delivery-latency statistics, from `MatchRobot::clock_offset()?.0`.
    pub fn set_clock_offset(&self, offset_s: f64) {
        self.lock().offset_s = Some(offset_s);
    }

    /// Wall seconds from acquisition to reception by this process; `None` without offset.
    pub fn latency_s(&self, sensor_id: &str) -> Option<Latency> {
        self.lock().latency.get(sensor_id).map(|&(n, total, worst)| Latency { mean_s: total / n as f64, max_s: worst, n })
    }

    pub fn count(&self, sensor_id: &str) -> u64 {
        self.lock().counts.get(sensor_id).copied().unwrap_or(0)
    }

    pub fn is_stale(&self, sensor_id: &str, max_age_s: f64) -> bool {
        self.age_s(sensor_id).is_none_or(|age| age > max_age_s)
    }

    /// Stop the feed and join the background thread. Idempotent.
    pub fn close(&self) {
        self.source.close();
        let handle = self.thread.lock().unwrap_or_else(|p| p.into_inner()).take();
        if let Some(handle) = handle {
            let _ = handle.join();
        }
    }
}

impl Drop for SensorCache {
    fn drop(&mut self) {
        self.close();
    }
}

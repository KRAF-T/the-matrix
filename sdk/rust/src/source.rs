//! Sensor source: polls encoders/IMU/LiDAR on the command connection and receives camera frames on
//! a reconnecting background thread (counterpart of `SimulationSensorSource`).

use std::collections::{BTreeMap, VecDeque};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use serde_json::Value;

use crate::camera_stream::{Frame, FrameStream};
use crate::connection::{Identity, SimulationConnection};
use crate::contracts::{CameraCalibration, CameraFrame, Measurement, Metadata};
use crate::error::{protocol, Error, Result};

const QUEUE_CAPACITY: usize = 8;

struct FrameQueue {
    frames: Mutex<VecDeque<Frame>>,
    ready: Condvar,
}

impl FrameQueue {
    fn lock(&self) -> std::sync::MutexGuard<'_, VecDeque<Frame>> {
        self.frames.lock().unwrap_or_else(|p| p.into_inner())
    }

    /// Push, dropping the oldest frame when full; returns true if a frame was dropped.
    fn push_drop_oldest(&self, frame: Frame) -> bool {
        let mut frames = self.lock();
        let dropped = frames.len() >= QUEUE_CAPACITY && frames.pop_front().is_some();
        frames.push_back(frame);
        self.ready.notify_one();
        dropped
    }

    /// Push, waiting while full; returns false if `stop` was raised first.
    fn push_blocking(&self, frame: Frame, stop: &AtomicBool) -> bool {
        let mut frames = self.lock();
        while frames.len() >= QUEUE_CAPACITY {
            if stop.load(Ordering::SeqCst) {
                return false;
            }
            frames = self.ready.wait_timeout(frames, Duration::from_millis(100)).unwrap_or_else(|p| p.into_inner()).0;
        }
        frames.push_back(frame);
        self.ready.notify_all();
        true
    }

    fn pop_until(&self, deadline: Instant) -> Option<Frame> {
        let mut frames = self.lock();
        loop {
            if let Some(frame) = frames.pop_front() {
                self.ready.notify_all();
                return Some(frame);
            }
            let now = Instant::now();
            if now >= deadline {
                return None;
            }
            frames = self.ready.wait_timeout(frames, deadline - now).unwrap_or_else(|p| p.into_inner()).0;
        }
    }
}

struct Shared {
    connection: Arc<SimulationConnection>,
    camera_port: u16,
    poll_interval: Duration,
    lossless: bool,
    stop: AtomicBool,
    consumed: AtomicBool,
    queue: FrameQueue,
    dropped_packets: AtomicU64,
    worker: Mutex<Option<JoinHandle<()>>>,
}

/// Cheap to clone; all clones share the same feed. Single consumer: `measurements()` works once.
#[derive(Clone)]
pub struct SensorSource {
    shared: Arc<Shared>,
}

impl SensorSource {
    /// Fetch calibrations on `connection` and prepare the camera receiver (not started yet).
    pub fn new(connection: Arc<SimulationConnection>, camera_port: u16) -> Result<Self> {
        Self::with_options(connection, camera_port, Duration::from_millis(20), false)
    }

    /// `lossless`: block the receiver on a full queue (TCP backpressure) instead of dropping the oldest frame.
    pub fn with_options(connection: Arc<SimulationConnection>, camera_port: u16, poll_interval: Duration, lossless: bool) -> Result<Self> {
        if poll_interval.is_zero() {
            return Err(Error::InvalidArgument("poll_interval must be positive".into()));
        }
        connection.calibrations()?;
        Ok(Self {
            shared: Arc::new(Shared {
                connection,
                camera_port,
                poll_interval,
                lossless,
                stop: AtomicBool::new(false),
                consumed: AtomicBool::new(false),
                queue: FrameQueue { frames: Mutex::new(VecDeque::new()), ready: Condvar::new() },
                dropped_packets: AtomicU64::new(0),
                worker: Mutex::new(None),
            }),
        })
    }

    fn identity(&self) -> &Identity {
        self.shared.connection.identity().expect("calibrations fetched in new()")
    }

    pub fn session_id(&self) -> &str {
        &self.identity().session_id
    }

    pub fn calibrations(&self) -> &BTreeMap<String, CameraCalibration> {
        &self.identity().calibrations
    }

    /// Camera groups dropped because the consumer was slower than the stream.
    pub fn dropped_packets(&self) -> u64 {
        self.shared.dropped_packets.load(Ordering::SeqCst)
    }

    /// Start the camera receiver and return the merged, time-ordered feed. Callable once.
    pub fn measurements(&self) -> Result<Measurements> {
        if self.shared.stop.load(Ordering::SeqCst) || self.shared.consumed.swap(true, Ordering::SeqCst) {
            return Err(Error::InvalidArgument("sensor source is already consumed or closed".into()));
        }
        let shared = Arc::clone(&self.shared);
        let handle = std::thread::Builder::new().name("sensor-camera".into()).spawn(move || receive(&shared))?;
        *self.shared.worker.lock().unwrap_or_else(|p| p.into_inner()) = Some(handle);
        Ok(Measurements { source: self.clone(), pending: VecDeque::new(), next_poll: Instant::now(), finished: false })
    }

    /// Stop the feed and join the camera thread. Close it before its connection.
    pub fn close(&self) {
        self.shared.stop.store(true, Ordering::SeqCst);
        self.shared.queue.ready.notify_all();
        let handle = self.shared.worker.lock().unwrap_or_else(|p| p.into_inner()).take();
        if let Some(handle) = handle {
            let _ = handle.join();
        }
    }

    fn decode_frame(&self, frame: Frame, out: &mut VecDeque<Measurement>) -> Result<()> {
        let identity = self.identity();
        if frame.session_id.as_deref().is_some_and(|s| s != identity.session_id) {
            return Err(Error::Simulator("simulation session changed; reconnect sensor source".into()));
        }
        let shared_central = identity
            .configuration
            .pointer("/simulation/central_camera_owner")
            .and_then(Value::as_str)
            == Some("both");
        for (camera_id, jpeg) in frame.jpeg.iter() {
            let Some(calibration) = identity.calibrations.get(camera_id) else {
                return protocol(format!("no calibration for camera {camera_id}"));
            };
            if let Some(ids) = &frame.calibration_ids {
                if ids.get(camera_id) != Some(&calibration.calibration_id) {
                    return protocol("camera calibration changed; reconnect sensor source");
                }
            }
            let info = frame.camera_metadata.as_ref().and_then(|m| m.get(camera_id));
            if let Some(info) = info {
                let size = (info.get("width").and_then(Value::as_u64), info.get("height").and_then(Value::as_u64));
                if size != (Some(calibration.width as u64), Some(calibration.height as u64)) {
                    return protocol("camera resolution does not match calibration");
                }
            }
            let expected_owner = if camera_id == "central" && shared_central { "shared" } else { identity.owner_id.as_str() };
            if !identity.match_session_id.is_empty() {
                let matches = info.is_some_and(|i| {
                    i.get("match_session_id").and_then(Value::as_str) == Some(identity.match_session_id.as_str())
                        && i.get("owner_id").and_then(Value::as_str) == Some(expected_owner)
                });
                if !matches {
                    return protocol("camera identity does not match assigned robot");
                }
            }
            let sequence = frame
                .camera_sequences
                .as_ref()
                .and_then(|s| s.get(camera_id).copied())
                .map_or(frame.frame_id, |s| s.max(0) as u64);
            let metadata = Metadata {
                sensor_id: camera_id.clone(),
                sequence,
                acquisition_time_s: frame.time_s,
                frame_id: format!("camera_{camera_id}"),
                valid: info.and_then(|i| i.get("valid")).and_then(Value::as_bool).unwrap_or(true),
                schema_version: crate::contracts::SCHEMA_VERSION,
                session_id: identity.session_id.clone(),
                acquisition_monotonic_us: frame.acquisition_monotonic_us,
                match_session_id: identity.match_session_id.clone(),
                owner_id: expected_owner.to_string(),
            };
            out.push_back(Measurement::Camera(CameraFrame {
                metadata,
                camera_id: camera_id.clone(),
                encoding: "jpeg".into(),
                width: calibration.width,
                height: calibration.height,
                calibration_id: calibration.calibration_id.clone(),
                image: jpeg.clone(),
            }));
        }
        Ok(())
    }
}

fn receive(shared: &Shared) {
    let token = shared.connection.auth_token().to_string();
    while !shared.stop.load(Ordering::SeqCst) {
        if let Ok(stream) = FrameStream::connect(shared.camera_port, Duration::from_millis(500), &token) {
            for item in stream {
                if shared.stop.load(Ordering::SeqCst) {
                    return;
                }
                let Ok(frame) = item else { break };
                if shared.lossless {
                    if !shared.queue.push_blocking(frame, &shared.stop) {
                        return;
                    }
                } else if shared.queue.push_drop_oldest(frame) {
                    shared.dropped_packets.fetch_add(1, Ordering::SeqCst);
                }
            }
        }
        std::thread::sleep(Duration::from_millis(100));
    }
}

/// Merged feed: every poll yields buffered encoder/IMU/LiDAR samples in acquisition order, camera
/// frames are yielded as they arrive. Ends after the first error or after `close()`.
pub struct Measurements {
    source: SensorSource,
    pending: VecDeque<Measurement>,
    next_poll: Instant,
    finished: bool,
}

impl Iterator for Measurements {
    type Item = Result<Measurement>;

    fn next(&mut self) -> Option<Self::Item> {
        let shared = &self.source.shared;
        loop {
            if self.finished || shared.stop.load(Ordering::SeqCst) {
                return None;
            }
            if let Some(sample) = self.pending.pop_front() {
                return Some(Ok(sample));
            }
            if Instant::now() >= self.next_poll {
                match shared.connection.sensor_samples() {
                    Ok(mut samples) => {
                        samples.sort_by(|a, b| a.metadata().acquisition_time_s.total_cmp(&b.metadata().acquisition_time_s));
                        self.pending.extend(samples);
                    }
                    Err(e) => {
                        self.finished = true;
                        return Some(Err(e));
                    }
                }
                self.next_poll = Instant::now() + shared.poll_interval;
                continue;
            }
            if let Some(frame) = shared.queue.pop_until(self.next_poll) {
                if let Err(e) = self.source.decode_frame(frame, &mut self.pending) {
                    self.finished = true;
                    return Some(Err(e));
                }
            }
        }
    }
}

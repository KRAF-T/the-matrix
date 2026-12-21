//! Command connection: newline-delimited JSON request/response over loopback TCP
//! (Rust counterpart of `sensor_foundations.simulation.SimulationConnection`).

use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{Shutdown, TcpStream, ToSocketAddrs};
use std::sync::{Mutex, OnceLock};
use std::time::{Duration, Instant};

use serde_json::{Map, Value};

use crate::contracts::{decode, CameraCalibration, ImuSample, LidarScan, Measurement, Metadata, WheelEncoderSample};
use crate::error::{protocol, Error, Result};
use crate::timing::{monotonic_s, TimingStats};

/// Longest accepted response line, bytes (newline included), as in the Python SDK.
pub const MAX_LINE_BYTES: usize = 16_000_000;

struct Io {
    writer: TcpStream,
    reader: BufReader<TcpStream>,
}

/// What `calibrations` returns once per connection: the robot's identity and description.
#[derive(Debug, Clone)]
pub struct Identity {
    pub session_id: String,
    pub match_session_id: String,
    pub owner_id: String,
    pub configuration: Value,
    pub lidar_hz: f64,
    pub imu_mount: Value,
    pub gravity_m_s2: Option<f64>,
    pub calibrations: BTreeMap<String, CameraCalibration>,
}

pub struct SimulationConnection {
    io: Mutex<Option<Io>>,
    auth_token: String,
    identity: OnceLock<Identity>,
    /// Wall-time instrumentation, milliseconds: `lock_wait.<action>` and `rtt.<action>`.
    pub timing: TimingStats,
}

pub(crate) fn connect_tcp(host: &str, port: u16, timeout: Duration) -> Result<TcpStream> {
    let mut last = None;
    for addr in (host, port).to_socket_addrs()? {
        match TcpStream::connect_timeout(&addr, timeout) {
            Ok(stream) => {
                stream.set_read_timeout(Some(timeout))?;
                stream.set_write_timeout(Some(timeout))?;
                return Ok(stream);
            }
            Err(e) => last = Some(e),
        }
    }
    Err(last.map(Error::Io).unwrap_or_else(|| Error::Protocol(format!("cannot resolve {host}"))))
}

/// Read one `\n`-terminated line of at most `MAX_LINE_BYTES`.
pub(crate) fn read_line(reader: &mut impl BufRead) -> Result<Vec<u8>> {
    let mut line = Vec::new();
    reader.by_ref().take(MAX_LINE_BYTES as u64 + 1).read_until(b'\n', &mut line)?;
    if line.is_empty() || line.len() > MAX_LINE_BYTES || !line.ends_with(b"\n") {
        return protocol("missing or oversized simulator response");
    }
    Ok(line)
}

/// Check a parsed response the way the Python SDK does.
pub(crate) fn check_response(line: &[u8]) -> Result<Value> {
    let result: Value = serde_json::from_slice(line)?;
    let Some(object) = result.as_object() else {
        return protocol("simulator response is not an object");
    };
    if object.contains_key("odometry") {
        return protocol("unsafe legacy simulator response includes ground truth");
    }
    match object.get("ok") {
        Some(Value::Bool(true)) => Ok(result),
        Some(Value::Bool(false)) => {
            Err(Error::Simulator(object.get("error").and_then(Value::as_str).unwrap_or("request failed").to_string()))
        }
        _ => protocol("simulator response has no ok field"),
    }
}

fn str_field(value: &Value, key: &str) -> String {
    value.get(key).and_then(Value::as_str).unwrap_or_default().to_string()
}

impl SimulationConnection {
    /// Connect and authenticate. `token: None` reads `MATRIX_ROBOT_TOKEN` (empty: no authentication).
    pub fn connect(host: &str, port: u16, timeout: Duration, token: Option<&str>) -> Result<Self> {
        let auth_token = match token {
            Some(t) => t.to_string(),
            None => std::env::var("MATRIX_ROBOT_TOKEN").unwrap_or_default(),
        };
        let stream = connect_tcp(host, port, timeout)?;
        // Request/response protocol: small commands must leave at once, not wait for Nagle.
        if std::env::var("MATRIX_TCP_NODELAY").map_or(true, |v| v != "0") {
            stream.set_nodelay(true)?;
        }
        let reader = BufReader::new(stream.try_clone()?);
        let connection = Self {
            io: Mutex::new(Some(Io { writer: stream, reader })),
            auth_token,
            identity: OnceLock::new(),
            timing: TimingStats::default(),
        };
        if !connection.auth_token.is_empty() {
            let mut fields = Map::new();
            fields.insert("token".into(), Value::String(connection.auth_token.clone()));
            if let Err(e) = connection.request("authenticate", fields) {
                connection.shutdown();
                return Err(e);
            }
        }
        Ok(connection)
    }

    pub fn auth_token(&self) -> &str {
        &self.auth_token
    }

    /// Send one request and return the checked response object.
    pub fn request(&self, action: &str, fields: Map<String, Value>) -> Result<Value> {
        let mut message = Map::new();
        message.insert("action".into(), Value::String(action.into()));
        message.insert("sensor_only".into(), Value::Bool(true));
        for (k, v) in fields {
            if let Value::Number(n) = &v {
                if n.as_f64().is_some_and(|x| !x.is_finite()) {
                    return Err(Error::InvalidArgument(format!("{k} must be finite")));
                }
            }
            message.insert(k, v);
        }
        let mut bytes = serde_json::to_vec(&Value::Object(message))?;
        bytes.push(b'\n');

        let waiting = Instant::now();
        let (sent, received, line) = {
            let mut guard = self.io.lock().unwrap_or_else(|p| p.into_inner());
            let io = guard.as_mut().ok_or_else(|| Error::Protocol("connection closed".into()))?;
            let sent = Instant::now();
            io.writer.write_all(&bytes)?;
            let line = read_line(&mut io.reader);
            (sent, Instant::now(), line)
        };
        self.timing.add(&format!("lock_wait.{action}"), 1000.0 * (sent - waiting).as_secs_f64());
        self.timing.add(&format!("rtt.{action}"), 1000.0 * (received - sent).as_secs_f64());
        check_response(&line?)
    }

    /// Estimate `(offset_s, error_bound_s)`: this process's `monotonic_s()` minus the simulator's
    /// monotonic clock, and the RTT/2 bound of the best attempt.
    pub fn clock_offset(&self, attempts: usize) -> Result<(f64, f64)> {
        let mut best: Option<(f64, f64)> = None;
        for _ in 0..attempts.max(1) {
            let before = monotonic_s();
            let reply = self.request("clock_sync", Map::new())?;
            let after = monotonic_s();
            let stamp = reply
                .get("monotonic_us")
                .and_then(Value::as_f64)
                .ok_or_else(|| Error::Protocol("clock_sync without monotonic_us".into()))?
                / 1e6;
            let sample = (after - before, (after + before) / 2.0 - stamp);
            if best.is_none_or(|b| sample.0 < b.0) {
                best = Some(sample);
            }
        }
        let (rtt, offset) = best.expect("at least one attempt");
        Ok((offset, rtt / 2.0))
    }

    /// Fetch (once) the session identity, configuration and camera calibrations.
    pub fn calibrations(&self) -> Result<&Identity> {
        if let Some(identity) = self.identity.get() {
            return Ok(identity);
        }
        let data = self.request("calibrations", Map::new())?;
        let session_id = data
            .get("session_id")
            .and_then(Value::as_str)
            .ok_or_else(|| Error::Protocol("calibrations without session_id".into()))?
            .to_string();
        let match_session_id = str_field(&data, "match_session_id");
        let owner_id = str_field(&data, "owner_id");
        if match_session_id.is_empty() != owner_id.is_empty() {
            return protocol("incomplete simulator identity");
        }
        let mut calibrations = BTreeMap::new();
        if let Some(map) = data.get("calibrations").and_then(Value::as_object) {
            for (name, value) in map {
                let calibration = CameraCalibration::deserialize_value(value.clone())?;
                calibrations.insert(name.clone(), calibration);
            }
        } else {
            return protocol("calibrations missing");
        }
        let identity = Identity {
            session_id,
            match_session_id,
            owner_id,
            configuration: data.get("configuration").cloned().unwrap_or(Value::Null),
            lidar_hz: data.get("lidar_hz").and_then(Value::as_f64).unwrap_or(10.0),
            imu_mount: data.get("imu_mount").cloned().unwrap_or(Value::Null),
            gravity_m_s2: data.get("gravity_m_s2").and_then(Value::as_f64),
            calibrations,
        };
        let _ = self.identity.set(identity);
        Ok(self.identity.get().expect("identity just set"))
    }

    /// Identity, if `calibrations()` was called.
    pub fn identity(&self) -> Option<&Identity> {
        self.identity.get()
    }

    fn check_identity(&self, metadata: &Metadata) -> Result<()> {
        if let Some(id) = self.identity.get() {
            if !id.match_session_id.is_empty()
                && (metadata.match_session_id != id.match_session_id
                    || metadata.owner_id != id.owner_id
                    || metadata.session_id != id.session_id)
            {
                return protocol("measurement identity does not match assigned robot");
            }
        }
        Ok(())
    }

    fn samples(&self, response: &Value, key: &str, out: &mut Vec<Measurement>) -> Result<()> {
        let items = response
            .get(key)
            .and_then(Value::as_array)
            .ok_or_else(|| Error::Protocol(format!("response without {key}")))?;
        for item in items {
            let sample = match key {
                "encoder_samples" => Measurement::Encoders(decode(item.clone(), WheelEncoderSample::validate)?),
                "imu_samples" => Measurement::Imu(decode(item.clone(), ImuSample::validate)?),
                "lidar_samples" => Measurement::Lidar(decode(item.clone(), LidarScan::validate)?),
                _ => unreachable!("unknown sample key"),
            };
            self.check_identity(sample.metadata())?;
            out.push(sample);
        }
        Ok(())
    }

    pub fn encoder_samples(&self) -> Result<Vec<WheelEncoderSample>> {
        let response = self.request("encoder_samples", Map::new())?;
        let mut out = Vec::new();
        self.samples(&response, "encoder_samples", &mut out)?;
        Ok(out
            .into_iter()
            .filter_map(|m| match m {
                Measurement::Encoders(s) => Some(s),
                _ => None,
            })
            .collect())
    }

    /// Encoders, then IMU, then LiDAR samples buffered since the previous call.
    pub fn sensor_samples(&self) -> Result<Vec<Measurement>> {
        let response = self.request("sensor_samples", Map::new())?;
        let mut out = Vec::new();
        for key in ["encoder_samples", "imu_samples", "lidar_samples"] {
            self.samples(&response, key, &mut out)?;
        }
        Ok(out)
    }

    fn shutdown(&self) {
        let mut guard = self.io.lock().unwrap_or_else(|p| p.into_inner());
        if let Some(io) = guard.take() {
            let _ = io.writer.shutdown(Shutdown::Both);
        }
    }

    /// Send `stop` (errors ignored) and close the socket. Idempotent.
    pub fn close(&self) {
        let open = self.io.lock().unwrap_or_else(|p| p.into_inner()).is_some();
        if open {
            let _ = self.request("stop", Map::new());
            self.shutdown();
        }
    }
}

impl Drop for SimulationConnection {
    fn drop(&mut self) {
        self.close();
    }
}

impl CameraCalibration {
    pub(crate) fn deserialize_value(value: Value) -> Result<Self> {
        serde::Deserialize::deserialize(value).map_err(|e| Error::Protocol(format!("invalid calibration: {e}")))
    }
}

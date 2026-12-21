//! Client for the experimental local hardware laboratory, separate from a match (`match_sdk.lab`).

use std::io::{BufReader, Write};
use std::net::TcpStream;
use std::time::Duration;

use serde::Deserialize;
use serde_json::{Map, Value};

use crate::connection::{connect_tcp, read_line};
use crate::error::{Error, Result};

#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct RangeSample {
    #[serde(rename = "id")]
    pub sensor_id: String,
    pub team: String,
    pub sequence: u64,
    pub timestamp_s: f64,
    pub available_at_s: f64,
    pub frame: String,
    pub distance_m: Option<f64>,
    pub status: String,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct DepthFrame {
    #[serde(rename = "id")]
    pub sensor_id: String,
    pub team: String,
    pub sequence: u64,
    pub timestamp_s: f64,
    pub available_at_s: f64,
    pub frame: String,
    pub rows: u32,
    pub columns: u32,
    pub distances_m: Vec<Option<f64>>,
    pub statuses: Vec<Value>,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct ContactSample {
    #[serde(rename = "id")]
    pub sensor_id: String,
    pub team: String,
    pub sequence: u64,
    pub timestamp_s: f64,
    pub available_at_s: f64,
    pub frame: String,
    pub active: bool,
}

/// One loopback-only laboratory client; commands are not match controls.
pub struct LabRobot {
    writer: TcpStream,
    reader: BufReader<TcpStream>,
}

impl LabRobot {
    pub fn connect(port: u16, timeout: Duration) -> Result<Self> {
        let writer = connect_tcp("127.0.0.1", port, timeout)?;
        let reader = BufReader::new(writer.try_clone()?);
        Ok(Self { writer, reader })
    }

    fn request(&mut self, action: &str, fields: Map<String, Value>) -> Result<Value> {
        let mut message = Map::new();
        message.insert("action".into(), action.into());
        message.extend(fields);
        let mut bytes = serde_json::to_vec(&Value::Object(message))?;
        bytes.push(b'\n');
        self.writer.write_all(&bytes)?;
        let result: Value = serde_json::from_slice(&read_line(&mut self.reader)?)?;
        if result.get("ok").and_then(Value::as_bool) != Some(true) {
            return Err(Error::Simulator(
                result.get("error").and_then(Value::as_str).unwrap_or("laboratory request failed").into(),
            ));
        }
        Ok(result)
    }

    fn samples<T: for<'de> Deserialize<'de>>(&mut self, action: &str) -> Result<Vec<T>> {
        let response = self.request(action, Map::new())?;
        let samples = response.get("samples").cloned().unwrap_or(Value::Array(vec![]));
        Vec::<T>::deserialize(samples).map_err(|e| Error::Protocol(format!("invalid laboratory sample: {e}")))
    }

    pub fn configuration(&mut self) -> Result<Value> {
        Ok(self.request("configuration", Map::new())?.get("configuration").cloned().unwrap_or(Value::Null))
    }

    pub fn range_samples(&mut self) -> Result<Vec<RangeSample>> {
        self.samples("samples")
    }

    pub fn depth_frames(&mut self) -> Result<Vec<DepthFrame>> {
        self.samples("tof_samples")
    }

    pub fn contact_samples(&mut self) -> Result<Vec<ContactSample>> {
        self.samples("contact_samples")
    }

    /// Move the sensor rig in discrete steps; this is not physical robot motion.
    pub fn advance(&mut self, distance_m: f64) -> Result<()> {
        let mut fields = Map::new();
        fields.insert("distance_m".into(), distance_m.into());
        self.request("advance", fields).map(|_| ())
    }

    pub fn reset(&mut self) -> Result<()> {
        self.request("reset", Map::new()).map(|_| ())
    }
}

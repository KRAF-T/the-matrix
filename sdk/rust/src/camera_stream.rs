//! Receiver of the binary camera stream (`EVT1` to `EVT5`), counterpart of `camera_stream.py`.

use std::collections::BTreeMap;
use std::io::{BufReader, ErrorKind, Read, Write};
use std::net::TcpStream;
use std::time::Duration;

use serde_json::Value;

use crate::connection::connect_tcp;
use crate::error::{protocol, Error, Result};

/// Camera order of the legacy `EVT1`..`EVT4` frames.
pub const LEGACY_CAMERAS: [&str; 3] = ["central", "lateral", "robot"];

/// One synchronized group of camera images (and, for some formats, the last LiDAR turn).
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    pub frame_id: u64,
    pub time_s: f64,
    /// `(camera_id, jpeg)` in the order the simulator sent them.
    pub jpeg: Vec<(String, Vec<u8>)>,
    pub lidar: Option<Vec<f64>>,
    pub lidar_time_s: Option<f64>,
    pub acquisition_monotonic_us: Option<u64>,
    pub lidar_monotonic_us: Option<u64>,
    pub camera_sequences: Option<BTreeMap<String, i64>>,
    pub session_id: Option<String>,
    pub calibration_ids: Option<BTreeMap<String, String>>,
    /// Per-camera `EVT5` metadata objects (`valid`, `width`, `height`, `owner_id`, ...).
    pub camera_metadata: Option<BTreeMap<String, Value>>,
}

impl Frame {
    pub fn image(&self, camera_id: &str) -> Option<&[u8]> {
        self.jpeg.iter().find(|(id, _)| id == camera_id).map(|(_, jpeg)| jpeg.as_slice())
    }
}

/// Iterator over the frames of one camera connection. `None` at a clean end of stream.
pub struct FrameStream<R: Read = TcpStream> {
    reader: BufReader<R>,
    done: bool,
}

impl FrameStream<TcpStream> {
    /// Connect to the loopback camera port; a non-empty token is sent first.
    pub fn connect(port: u16, timeout: Duration, token: &str) -> Result<Self> {
        let mut stream = connect_tcp("127.0.0.1", port, timeout)?;
        if !token.is_empty() {
            let mut message = serde_json::to_vec(&serde_json::json!({"action": "authenticate", "token": token}))?;
            message.push(b'\n');
            stream.write_all(&message)?;
        }
        Ok(Self::new(stream))
    }
}

fn read_exact(reader: &mut impl Read, n: usize, what: &str) -> Result<Vec<u8>> {
    let mut buffer = vec![0u8; n];
    reader.read_exact(&mut buffer).map_err(|e| match e.kind() {
        ErrorKind::UnexpectedEof => Error::Protocol(format!("incomplete {what}")),
        _ => Error::Io(e),
    })?;
    Ok(buffer)
}

fn u32_le(b: &[u8]) -> u32 {
    u32::from_le_bytes(b.try_into().unwrap())
}

fn u64_le(b: &[u8]) -> u64 {
    u64::from_le_bytes(b.try_into().unwrap())
}

fn f64_le(b: &[u8]) -> f64 {
    f64::from_le_bytes(b.try_into().unwrap())
}

impl<R: Read> FrameStream<R> {
    pub fn new(inner: R) -> Self {
        Self { reader: BufReader::new(inner), done: false }
    }

    /// Read the 4-byte magic; `Ok(None)` when the stream ends cleanly before it.
    fn magic(&mut self) -> Result<Option<[u8; 4]>> {
        let mut magic = [0u8; 4];
        let mut filled = 0;
        while filled < 4 {
            match self.reader.read(&mut magic[filled..]) {
                Ok(0) if filled == 0 => return Ok(None),
                Ok(0) => return protocol("incomplete frame header"),
                Ok(n) => filled += n,
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(e) => return Err(Error::Io(e)),
            }
        }
        Ok(Some(magic))
    }

    fn read_frame(&mut self) -> Result<Option<Frame>> {
        let Some(magic) = self.magic()? else { return Ok(None) };
        if &magic == b"EVT5" {
            return self.read_evt5().map(Some);
        }
        self.read_legacy(magic).map(Some)
    }

    fn read_evt5(&mut self) -> Result<Frame> {
        let count = u32_le(&read_exact(&mut self.reader, 4, "EVT5 header")?) as usize;
        if !(1..=1_000_000).contains(&count) {
            return protocol("invalid EVT5 size");
        }
        let raw = read_exact(&mut self.reader, count, "EVT5 metadata")?;
        let envelope: Value = serde_json::from_slice(&raw)?;
        if envelope.get("schema_version").and_then(Value::as_i64) != Some(1) {
            return protocol("unknown EVT5 version");
        }
        let session = envelope.get("session_id").cloned().unwrap_or(Value::Null);
        let acquisition_time = envelope.get("acquisition_time_s").cloned().unwrap_or(Value::Null);
        let acquisition_us = envelope.get("acquisition_monotonic_us").cloned().unwrap_or(Value::Null);
        let cameras = envelope.get("cameras").and_then(Value::as_array).ok_or(Error::Protocol("EVT5 without cameras".into()))?;

        let mut jpeg = Vec::new();
        let mut sequences = BTreeMap::new();
        let mut calibrations = BTreeMap::new();
        let mut metadata = BTreeMap::new();
        for camera in cameras {
            let name = camera.get("sensor_id").and_then(Value::as_str).unwrap_or_default().to_string();
            let size = camera.get("payload_size").and_then(Value::as_u64).unwrap_or(0);
            let positive = |k: &str| camera.get(k).and_then(Value::as_i64).is_some_and(|v| v > 0);
            let valid = !name.is_empty()
                && !jpeg.iter().any(|(n, _): &(String, Vec<u8>)| n == &name)
                && (1..=64_000_000).contains(&size)
                && camera.get("session_id") == Some(&session)
                && camera.get("schema_version").and_then(Value::as_i64) == Some(1)
                && num_eq(camera.get("acquisition_time_s"), &acquisition_time)
                && num_eq(camera.get("acquisition_monotonic_us"), &acquisition_us)
                && camera.get("encoding").and_then(Value::as_str) == Some("jpeg")
                && camera.get("frame_id").and_then(Value::as_str) == Some(&format!("camera_{name}"))
                && positive("width")
                && positive("height");
            if !valid {
                return protocol("invalid EVT5 camera metadata");
            }
            let image = read_exact(&mut self.reader, size as usize, "EVT5 image")?;
            sequences.insert(name.clone(), camera.get("sequence").and_then(Value::as_i64).unwrap_or(0));
            calibrations.insert(name.clone(), camera.get("calibration_id").and_then(Value::as_str).unwrap_or_default().to_string());
            metadata.insert(name.clone(), camera.clone());
            jpeg.push((name, image));
        }
        let scan = envelope.get("lidar").ok_or(Error::Protocol("EVT5 without lidar".into()))?;
        let distances = scan
            .get("distances")
            .and_then(Value::as_array)
            .ok_or(Error::Protocol("EVT5 lidar without distances".into()))?
            .iter()
            .map(|v| v.as_f64().ok_or(Error::Protocol("non-numeric lidar distance".into())))
            .collect::<Result<Vec<f64>>>()?;
        Ok(Frame {
            frame_id: envelope.get("sequence").and_then(Value::as_u64).unwrap_or(0),
            time_s: acquisition_time.as_f64().ok_or(Error::Protocol("EVT5 without acquisition time".into()))?,
            jpeg,
            lidar: Some(distances),
            lidar_time_s: scan.get("time_s").and_then(Value::as_f64),
            acquisition_monotonic_us: acquisition_us.as_u64(),
            lidar_monotonic_us: scan.get("monotonic_us").and_then(Value::as_u64),
            camera_sequences: Some(sequences),
            session_id: session.as_str().map(str::to_string),
            calibration_ids: Some(calibrations),
            camera_metadata: Some(metadata),
        })
    }

    fn read_legacy(&mut self, magic: [u8; 4]) -> Result<Frame> {
        // struct "<4sQdIII": magic, frame id, time, three JPEG sizes.
        let header = read_exact(&mut self.reader, 28, "frame header")?;
        let frame_id = u64_le(&header[0..8]);
        let time_s = f64_le(&header[8..16]);
        let sizes = [u32_le(&header[16..20]), u32_le(&header[20..24]), u32_le(&header[24..28])];
        let evt4 = &magic == b"EVT4";
        if !matches!(&magic, b"EVT1" | b"EVT2" | b"EVT3" | b"EVT4") || sizes.iter().any(|&s| s > 4_000_000 || (s == 0 && !evt4)) {
            return protocol("invalid frame header");
        }
        let mut jpeg = Vec::new();
        for (camera, &size) in LEGACY_CAMERAS.iter().zip(&sizes) {
            if size == 0 {
                continue;
            }
            jpeg.push((camera.to_string(), read_exact(&mut self.reader, size as usize, "image")?));
        }
        let (mut lidar, mut lidar_time) = (None, None);
        if matches!(&magic, b"EVT2" | b"EVT3" | b"EVT4") {
            let info = read_exact(&mut self.reader, 12, "lidar header")?;
            lidar_time = Some(f64_le(&info[0..8]));
            let count = u32_le(&info[8..12]) as usize;
            if count != 450 {
                return protocol(format!("invalid lidar point count: {count}"));
            }
            let data = read_exact(&mut self.reader, count * 4, "lidar scan")?;
            lidar = Some(data.chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap()) as f64).collect());
        }
        let (mut acquisition_us, mut lidar_us) = (None, None);
        if matches!(&magic, b"EVT3" | b"EVT4") {
            let clocks = read_exact(&mut self.reader, 16, "monotonic timestamps")?;
            acquisition_us = Some(u64_le(&clocks[0..8]));
            lidar_us = Some(u64_le(&clocks[8..16]));
        }
        let mut sequences = None;
        if evt4 {
            let data = read_exact(&mut self.reader, 24, "sequence numbers")?;
            sequences = Some(
                LEGACY_CAMERAS
                    .iter()
                    .enumerate()
                    .map(|(i, c)| (c.to_string(), i64::from_le_bytes(data[i * 8..i * 8 + 8].try_into().unwrap())))
                    .collect(),
            );
        }
        Ok(Frame {
            frame_id,
            time_s,
            jpeg,
            lidar,
            lidar_time_s: lidar_time,
            acquisition_monotonic_us: acquisition_us,
            lidar_monotonic_us: lidar_us,
            camera_sequences: sequences,
            session_id: None,
            calibration_ids: None,
            camera_metadata: None,
        })
    }
}

/// JSON numbers compare by value (`0.3` equals `0.3`, `5` equals `5.0`), like Python's `==`.
fn num_eq(a: Option<&Value>, b: &Value) -> bool {
    match (a, b) {
        (Some(Value::Number(x)), Value::Number(y)) => match (x.as_i64(), y.as_i64()) {
            (Some(i), Some(j)) => i == j,
            _ => x.as_f64() == y.as_f64(),
        },
        (Some(x), y) => x == y,
        (None, _) => false,
    }
}

impl<R: Read> Iterator for FrameStream<R> {
    type Item = Result<Frame>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.done {
            return None;
        }
        match self.read_frame() {
            Ok(Some(frame)) => Some(Ok(frame)),
            Ok(None) => {
                self.done = true;
                None
            }
            Err(e) => {
                self.done = true;
                Some(Err(e))
            }
        }
    }
}

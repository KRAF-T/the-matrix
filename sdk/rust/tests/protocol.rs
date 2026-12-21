//! Protocol tests without Godot: a fake simulator replays responses captured from the real one
//! (`tests/fixtures/*.json`, Godot `--sensor-foundations --dual-idle`, yellow robot).

use std::io::{BufRead, BufReader, Cursor, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use match_sdk::camera_stream::FrameStream;
use match_sdk::{
    team_to_world, team_yaw_to_world, world_yaw_to_team, Error, GripperCommand, LidarScan, MatchRobot, Measurement,
    Options, ProgramInfo, Team, WheelEncoderSample,
};
use serde_json::{json, Value};

fn fixture(name: &str) -> Value {
    let path = format!("{}/tests/fixtures/{name}.json", env!("CARGO_MANIFEST_DIR"));
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn session() -> (String, String) {
    let c = fixture("calibrations");
    (c["session_id"].as_str().unwrap().into(), c["match_session_id"].as_str().unwrap().into())
}

/// An `EVT5` group with one `lateral` JPEG, consistent with the calibrations fixture.
fn evt5(sequence: u64, time_s: f64, image: &[u8]) -> Vec<u8> {
    let (session_id, match_session_id) = session();
    let envelope = json!({
        "schema_version": 1, "sequence": sequence, "session_id": session_id,
        "acquisition_time_s": time_s, "acquisition_monotonic_us": 1_000_000 + sequence,
        "cameras": [{
            "sensor_id": "lateral", "payload_size": image.len(), "session_id": session_id,
            "schema_version": 1, "acquisition_time_s": time_s, "acquisition_monotonic_us": 1_000_000 + sequence,
            "encoding": "jpeg", "frame_id": "camera_lateral", "width": 640, "height": 360,
            "sequence": sequence, "calibration_id": "sim_lateral_640x360_v1", "valid": true,
            "match_session_id": match_session_id, "owner_id": "yellow"
        }],
        "lidar": {"distances": [0.5, 0.0, 1.25], "time_s": time_s, "monotonic_us": 999_999}
    });
    let meta = serde_json::to_vec(&envelope).unwrap();
    let mut out = b"EVT5".to_vec();
    out.extend((meta.len() as u32).to_le_bytes());
    out.extend(meta);
    out.extend(image);
    out
}

#[test]
fn decodes_captured_sensor_samples() {
    let samples = fixture("sensor_samples");
    let encoders: Vec<WheelEncoderSample> = serde_json::from_value(samples["encoder_samples"].clone()).unwrap();
    assert_eq!(encoders[0].wheel_ids, ["front_left", "rear_left", "front_right", "rear_right"]);
    assert_eq!(encoders[0].ticks_per_revolution, 1024);
    encoders[0].validate().unwrap();
    let scans: Vec<LidarScan> = serde_json::from_value(samples["lidar_samples"].clone()).unwrap();
    assert_eq!(scans[0].distances_m.len(), 450);
    scans[0].validate().unwrap();
    assert_eq!(scans[0].metadata.owner_id, "yellow");
}

#[test]
fn accepts_integral_floats_and_rejects_bad_samples() {
    let mut item = fixture("sensor_samples")["encoder_samples"][0].clone();
    item["metadata"]["sequence"] = json!(7.0);
    item["cumulative_ticks"] = json!([1.0, 2, 3, 4]);
    let sample: WheelEncoderSample = serde_json::from_value(item.clone()).unwrap();
    assert_eq!((sample.metadata.sequence, sample.cumulative_ticks[0]), (7, 1));
    item["metadata"]["sequence"] = json!(7.5);
    assert!(serde_json::from_value::<WheelEncoderSample>(item.clone()).is_err());
    item["metadata"]["sequence"] = json!(7);
    item["wheel_ids"] = json!(["front_left"]);
    let bad: WheelEncoderSample = serde_json::from_value(item).unwrap();
    assert!(bad.validate().is_err());
}

#[test]
fn decodes_evt5_and_legacy_frames() {
    let mut bytes = evt5(3, 0.1, b"\xff\xd8jpeg");
    // EVT2: header "<4sQdIII", three images, then the 450-point LiDAR turn.
    bytes.extend(b"EVT2");
    bytes.extend(9u64.to_le_bytes());
    bytes.extend(0.3f64.to_le_bytes());
    for size in [1u32, 2, 3] {
        bytes.extend(size.to_le_bytes());
    }
    bytes.extend(b"abbccc");
    bytes.extend(0.25f64.to_le_bytes());
    bytes.extend(450u32.to_le_bytes());
    for i in 0..450 {
        bytes.extend((i as f32 / 100.0).to_le_bytes());
    }
    let frames: Vec<_> = FrameStream::new(Cursor::new(bytes)).collect::<Result<_, _>>().unwrap();
    assert_eq!(frames.len(), 2);
    assert_eq!(frames[0].image("lateral"), Some(&b"\xff\xd8jpeg"[..]));
    assert_eq!(frames[0].lidar.as_deref(), Some(&[0.5, 0.0, 1.25][..]));
    assert_eq!(frames[1].image("robot"), Some(&b"ccc"[..]));
    assert_eq!(frames[1].lidar.as_ref().unwrap()[100], 1.0);
}

#[test]
fn rejects_inconsistent_evt5_and_truncation() {
    let mut bytes = evt5(1, 0.1, b"abc");
    let text = String::from_utf8_lossy(&bytes).replace("\"encoding\":\"jpeg\"", "\"encoding\":\"png!\"");
    bytes = text.into_bytes();
    assert!(matches!(FrameStream::new(Cursor::new(bytes)).next(), Some(Err(Error::Protocol(_)))));
    let mut truncated = evt5(1, 0.1, b"abcdef");
    truncated.truncate(truncated.len() - 2);
    assert!(matches!(FrameStream::new(Cursor::new(truncated)).next(), Some(Err(Error::Protocol(_)))));
}

#[test]
fn frame_helpers_rotate_blue() {
    assert_eq!(team_to_world([1.0, 0.5, 0.2], Team::Blue), [-1.0, -0.5, 0.2]);
    assert_eq!(team_to_world([1.0, 0.5, 0.2], Team::Yellow), [1.0, 0.5, 0.2]);
    let yaw = team_yaw_to_world(0.25, Team::Blue);
    assert!((world_yaw_to_team(yaw, Team::Blue) - 0.25).abs() < 1e-12);
    assert!("green".parse::<Team>().is_err());
}

// -- fake simulator ---------------------------------------------------------------------------------

#[derive(Default)]
struct Log {
    requests: Vec<Value>,
}

/// Command server replaying the fixtures; returns its port and the request log.
fn fake_command_server(inject_ground_truth: bool) -> (u16, Arc<Mutex<Log>>) {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = listener.local_addr().unwrap().port();
    let log = Arc::new(Mutex::new(Log::default()));
    let shared = Arc::clone(&log);
    std::thread::spawn(move || {
        let (stream, _) = listener.accept().unwrap();
        let mut writer = stream.try_clone().unwrap();
        let start = Instant::now();
        let mut polls = 0u64;
        for line in BufReader::new(stream).lines() {
            let Ok(line) = line else { return };
            let request: Value = serde_json::from_str(&line).unwrap();
            shared.lock().unwrap().requests.push(request.clone());
            let mut reply = match request["action"].as_str().unwrap() {
                "calibrations" => fixture("calibrations"),
                "sensor_samples" => {
                    polls += 1;
                    let mut samples = fixture("sensor_samples");
                    // Fresh, increasing sequences at every poll.
                    for key in ["encoder_samples", "imu_samples", "lidar_samples"] {
                        for (i, item) in samples[key].as_array_mut().unwrap().iter_mut().enumerate() {
                            item["metadata"]["sequence"] = json!(polls * 2 + i as u64);
                            item["metadata"]["acquisition_time_s"] = json!(polls as f64 * 0.02 + i as f64 * 0.01);
                        }
                    }
                    samples
                }
                "gripper" if request["command"] == "nope" => fixture("bad"),
                "clock_sync" => {
                    let mut r = fixture("clock_sync");
                    r["monotonic_us"] = json!(start.elapsed().as_micros() as u64);
                    r
                }
                _ => fixture("status"),
            };
            if inject_ground_truth && request["action"] == "status" {
                reply["odometry"] = json!({"x": 0});
            }
            let mut bytes = serde_json::to_vec(&reply).unwrap();
            bytes.push(b'\n');
            if writer.write_all(&bytes).is_err() {
                return;
            }
        }
    });
    (port, log)
}

/// Camera server sending a few EVT5 groups per connection, then holding it open.
fn fake_camera_server() -> u16 {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = listener.local_addr().unwrap().port();
    std::thread::spawn(move || {
        for stream in listener.incoming() {
            let Ok(mut stream): Result<TcpStream, _> = stream else { return };
            std::thread::spawn(move || {
                for i in 0..5u64 {
                    if stream.write_all(&evt5(i, i as f64 / 30.0, b"\xff\xd8fake")).is_err() {
                        return;
                    }
                    std::thread::sleep(Duration::from_millis(30));
                }
                std::thread::sleep(Duration::from_secs(2));
            });
        }
    });
    port
}

fn connect(command_port: u16, camera_port: u16) -> MatchRobot {
    let options = Options { command_port: Some(command_port), camera_port: Some(camera_port), token: Some(String::new()),
        program: ProgramInfo::new("", "0.3", "Équipe test"), ..Options::default() };
    MatchRobot::connect(Team::Yellow, options).unwrap()
}

#[test]
fn robot_commands_and_sensor_cache_against_fake_simulator() {
    let (command_port, log) = fake_command_server(false);
    let robot = connect(command_port, fake_camera_server());
    assert_eq!(robot.owner_id(), "yellow");
    assert!(robot.camera_calibrations().contains_key("lateral"));
    assert_eq!(robot.inventory().cameras, ["lateral", "robot"]);
    {
        let requests = &log.lock().unwrap().requests;
        let identify = requests.iter().find(|r| r["action"] == "identify").expect("identify sent at connection");
        assert_eq!(identify["language"], "Rust");
        assert_eq!(identify["version"], "0.3");
        assert_eq!(identify["author"], "Équipe test");
        assert!(!identify["name"].as_str().unwrap().is_empty(), "name falls back to the executable");
    }

    let status = robot.drive(0.2, 0.0, -0.1).unwrap();
    assert!(status.started);
    assert_eq!(status.gripper.status, "ouverte");
    robot.set_wheels(0.4, 0.0, 0.0, 0.0).unwrap();
    robot.gripper(GripperCommand::Level3).unwrap();
    assert!(matches!(robot.drive(1.5, 0.0, 0.0), Err(Error::InvalidArgument(_))));
    assert!(matches!(robot.drive(f64::NAN, 0.0, 0.0), Err(Error::InvalidArgument(_))));
    let (_, bound) = robot.clock_offset(3).unwrap();
    assert!(bound >= 0.0);

    let sensors = robot.start_sensors().unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    while (sensors.latest_camera("lateral").is_none() || sensors.count("imu") < 4) && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(20));
    }
    sensors.check().unwrap();
    let frame = sensors.latest_camera("lateral").expect("camera frame");
    assert_eq!((frame.width, frame.height, frame.metadata.owner_id.as_str()), (640, 360, "yellow"));
    assert!(sensors.latest_encoders().is_some() && sensors.latest_lidar().is_some());
    assert!(sensors.rate_hz("imu") > 0.0);
    assert!(!sensors.is_stale("imu", 1.0));
    assert!(matches!(sensors.latest("imu").as_deref(), Some(Measurement::Imu(_))));
    assert!(robot.measurements().is_err(), "the feed is single-consumer");

    drop(robot);
    let requests = &log.lock().unwrap().requests;
    let drive = requests.iter().find(|r| r["action"] == "drive").unwrap();
    assert_eq!((drive["forward"].as_f64(), drive["turn"].as_f64(), drive["sensor_only"].as_bool()), (Some(0.2), Some(-0.1), Some(true)));
    let wheels = requests.iter().find(|r| r["action"] == "wheels").unwrap();
    assert_eq!(wheels["fl"].as_f64(), Some(0.4));
    assert!(requests.iter().any(|r| r["action"] == "gripper" && r["command"] == "level3"));
    assert_eq!(requests.last().unwrap()["action"], "stop", "closing stops the motors");
}

#[test]
fn refusals_and_ground_truth_are_errors() {
    let (command_port, _) = fake_command_server(true);
    let robot = connect(command_port, fake_camera_server());
    assert!(matches!(robot.status(), Err(Error::Protocol(m)) if m.contains("ground truth")));
    let refused = robot.connection_request_for_test();
    assert!(matches!(refused, Err(Error::Simulator(m)) if m == "commande pince inconnue"));
}

trait RawGripper {
    fn connection_request_for_test(&self) -> match_sdk::Result<Value>;
}

impl RawGripper for MatchRobot {
    /// The typed API cannot send an unknown gripper command; go through the raw connection.
    fn connection_request_for_test(&self) -> match_sdk::Result<Value> {
        let mut fields = serde_json::Map::new();
        fields.insert("command".into(), "nope".into());
        self.connection().request("gripper", fields)
    }
}

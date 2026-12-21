//! Starter match program in Rust: exercises and checks every public SDK interface.
//! Line-for-line port of `examples/match_starter/main.py`; the two can play against each other.
//!
//! Phases, in simulated seconds:
//!
//!     READ     read every sensor for 1 s
//!     GRIPPER  open / level1 / close / lift / open, watching the feedback (done while stationary)
//!     BACKWARD chassis backward (the start pose faces the table edge: back away first)
//!     FORWARD  chassis forward           -> all four wheels turn forward
//!     LATERAL  chassis to the right      -> mecanum diagonal pattern (FL+, RL-, FR-, RR+)
//!     ROTATE   rotate counter-clockwise  -> positive yaw rate on the gyroscope
//!     WHEELS   each motor alone for 0.4 s with set_wheels()
//!     STOP     stop and report; the program also stops if the match ends or time runs low
//!
//! Exits with status 1 if a check fails.
//!
//!     cargo run --release --example match_starter -- --team yellow [--command-port N] [--camera-port N]

use std::collections::{BTreeMap, HashMap};
use std::fmt::Display;
use std::time::Duration;

use match_sdk::{GripperCommand, MatchRobot, MatchStatus, Measurement, Options, SensorCache, Team};

const LOOP: Duration = Duration::from_millis(50); // wall-clock pause between iterations (commands expire after 0.5 sim s)
const SAFETY_MARGIN_S: f64 = 1.0; // stop moving this long before the end of the match
const WHEELS: [&str; 4] = ["front_left", "rear_left", "front_right", "rear_right"];

fn log(level: &str, message: impl Display) {
    let t = match_sdk::timing::monotonic_s();
    eprintln!("{t:9.3} {level} {message}");
}

enum Stop {
    /// The match has ended or the remaining time is too short to continue.
    MatchOver(String),
    Sdk(match_sdk::Error),
}

impl From<match_sdk::Error> for Stop {
    fn from(e: match_sdk::Error) -> Self {
        Stop::Sdk(e)
    }
}

type Step<T = ()> = Result<T, Stop>;

struct Starter<'a> {
    robot: &'a MatchRobot,
    sensors: &'a SensorCache,
    results: Vec<(String, bool)>,
    status: MatchStatus,
}

impl<'a> Starter<'a> {
    fn new(robot: &'a MatchRobot) -> Step<Self> {
        let sensors = robot.start_sensors()?;
        let status = robot.status()?;
        Ok(Self { robot, sensors, results: Vec::new(), status })
    }

    // -- time -------------------------------------------------------------------------------------
    /// Refresh the match clock (the status also keeps the 0.5 s command watchdog informed).
    fn tick(&mut self) -> Step<f64> {
        std::thread::sleep(LOOP);
        self.sensors.check()?; // fails if the sensor feed died (disconnection)
        self.status = self.robot.status()?;
        if self.status.ended || self.status.remaining_s() < SAFETY_MARGIN_S {
            return Err(Stop::MatchOver(format!(
                "match over: ended={} remaining={:.1}s",
                self.status.ended,
                self.status.remaining_s()
            )));
        }
        Ok(self.status.time_s)
    }

    /// Call `command` every iteration for `duration_s` simulated seconds.
    fn run_for(&mut self, duration_s: f64, mut command: impl FnMut(&MatchRobot, &SensorCache) -> match_sdk::Result<()>) -> Step {
        let end = self.status.time_s + duration_s;
        while self.tick()? < end {
            command(self.robot, self.sensors)?;
        }
        Ok(())
    }

    fn stop_for(&mut self, duration_s: f64) -> Step {
        self.run_for(duration_s, |robot, _| robot.stop().map(drop))
    }

    // -- sensor helpers ---------------------------------------------------------------------------
    fn ticks(&self) -> Option<HashMap<String, i64>> {
        let sample = self.sensors.latest_encoders()?;
        Some(sample.wheel_ids.into_iter().zip(sample.cumulative_ticks).collect())
    }

    fn check(&mut self, name: &str, ok: bool, detail: impl Display) {
        self.results.push((name.to_string(), ok));
        log("INFO", format!("{name:<28} {} {detail}", if ok { "PASS" } else { "FAIL" }));
    }

    // -- phases -----------------------------------------------------------------------------------
    fn read_sensors(&mut self) -> Step {
        self.run_for(1.0, |_, _| Ok(()))?;
        // 'central' is present only when the configuration gives each team its own mast camera.
        let cameras = self.robot.inventory().cameras;
        let mut ids = vec!["lidar", "imu", "wheel_encoders", "robot", "lateral"];
        if cameras.iter().any(|c| c == "central") {
            ids.push("central");
        }
        for sensor_id in ids {
            let name = format!("sensor {sensor_id}");
            let Some(sample) = self.sensors.latest(sensor_id) else {
                self.check(&name, false, "no sample received");
                continue;
            };
            let mut detail = format!(
                "{:.1} Hz, age {:.2} s",
                self.sensors.rate_hz(sensor_id),
                self.sensors.age_s(sensor_id).unwrap_or(f64::NAN)
            );
            match sample.as_ref() {
                Measurement::Lidar(scan) => {
                    let valid = scan.valid_points.iter().filter(|&&ok| ok).count();
                    detail += &format!(", {valid}/{} valid points", scan.distances_m.len());
                }
                Measurement::Camera(frame) => {
                    detail += &format!(", {}x{} {}, {} bytes", frame.width, frame.height, frame.encoding, frame.image.len());
                }
                _ => {}
            }
            self.check(&name, true, detail);
        }
        Ok(())
    }

    fn movement(
        &mut self,
        name: &str,
        command: impl Fn(&MatchRobot) -> match_sdk::Result<MatchStatus>,
        expect: impl Fn(&HashMap<&str, i64>, f64) -> bool,
    ) -> Step {
        let before = self.ticks();
        let (mut yaw_sum, mut yaw_n) = (0.0, 0usize);
        self.run_for(1.5, |robot, sensors| {
            command(robot)?;
            if let Some(imu) = sensors.latest_imu() {
                yaw_sum += imu.angular_velocity_rad_s[2];
                yaw_n += 1;
            }
            Ok(())
        })?;
        self.robot.stop()?;
        let after = self.ticks();
        let (Some(before), Some(after)) = (before, after) else {
            self.check(name, false, "no encoder data");
            return Ok(());
        };
        let delta: HashMap<&str, i64> = WHEELS.iter().map(|&w| (w, after[w] - before[w])).collect();
        let mean_yaw = yaw_sum / yaw_n.max(1) as f64;
        let shown: BTreeMap<_, _> = delta.iter().collect();
        let ok = expect(&delta, mean_yaw);
        self.check(name, ok, format!("ticks {shown:?} mean gyro z {mean_yaw:+.3} rad/s ({yaw_n} samples)"));
        self.stop_for(0.3)
    }

    fn single_wheels(&mut self) -> Step {
        let mut seen = BTreeMap::new();
        for (index, wheel) in WHEELS.iter().enumerate() {
            let mut values = [0.0; 4];
            values[index] = 0.4;
            let before = self.ticks();
            self.run_for(0.4, |robot, _| robot.set_wheels(values[0], values[1], values[2], values[3]).map(drop))?;
            let after = self.ticks();
            self.robot.stop()?;
            let delta = match (before, after) {
                (Some(b), Some(a)) => a[*wheel] - b[*wheel],
                _ => 0,
            };
            seen.insert(*wheel, delta);
            self.stop_for(0.2)?;
        }
        let ok = seen.values().all(|&v| v > 0);
        self.check("motors (set_wheels)", ok, format!("ticks {seen:?}"));
        Ok(())
    }

    fn gripper(&mut self) -> Step {
        let mut heights = Vec::new();
        for command in [GripperCommand::Open, GripperCommand::Level1, GripperCommand::Close, GripperCommand::Lift, GripperCommand::Open] {
            self.robot.gripper(command)?;
            self.stop_for(1.2)?;
            let g = self.status.gripper.clone();
            heights.push((g.height_m * 1000.0).round() as i64);
            log(
                "INFO",
                format!(
                    "gripper {:<7} height {:.3} m target {:.3} m status {:?} holding {}",
                    command.as_str(),
                    g.height_m,
                    g.target_height_m,
                    g.status,
                    g.holding
                ),
            );
        }
        heights.sort_unstable();
        heights.dedup();
        let distinct = heights.len();
        self.check("gripper feedback", distinct > 1, format!("{distinct} distinct heights"));
        Ok(())
    }

    fn phase(&mut self, name: &str) -> Step {
        log("INFO", format!("--- {name} (t={:.1} s, {:.1} s left)", self.status.time_s, self.status.remaining_s()));
        match name {
            "read sensors" => self.read_sensors(),
            "gripper" => self.gripper(),
            "backward" => self.movement("drive backward", |r| r.drive(-0.5, 0.0, 0.0), |d, _| WHEELS.iter().all(|w| d[w] < 0)),
            "forward" => self.movement("drive forward", |r| r.drive(0.3, 0.0, 0.0), |d, _| WHEELS.iter().all(|w| d[w] > 0)),
            "lateral" => self.movement(
                "drive right",
                |r| r.drive(0.0, 0.3, 0.0),
                |d, _| d["front_left"] > 0 && d["rear_right"] > 0 && d["rear_left"] < 0 && d["front_right"] < 0,
            ),
            "rotate" => self.movement(
                "rotate counter-clockwise",
                |r| r.drive(0.0, 0.0, 0.5),
                |d, w| w > 0.05 && d["front_right"] > 0 && d["front_left"] < 0,
            ),
            "wheels" => self.single_wheels(),
            _ => unreachable!("unknown phase"),
        }
    }

    fn run(&mut self) -> Result<i32, match_sdk::Error> {
        let phases = ["read sensors", "gripper", "backward", "forward", "lateral", "rotate", "wheels"];
        let mut outcome = Ok(());
        for name in phases {
            match self.phase(name) {
                Ok(()) => {}
                Err(Stop::MatchOver(message)) => {
                    log("WARNING", message);
                    break;
                }
                Err(Stop::Sdk(e)) => {
                    outcome = Err(e);
                    break;
                }
            }
        }
        let stopped = self.robot.stop(); // always leave the motors stopped
        outcome?;
        stopped?;
        let failed: Vec<&str> = self.results.iter().filter(|(_, ok)| !ok).map(|(n, _)| n.as_str()).collect();
        log("INFO", format!("summary: {} passed, {} failed {failed:?}", self.results.len() - failed.len(), failed.len()));
        Ok(if !failed.is_empty() || self.results.is_empty() { 1 } else { 0 })
    }
}

struct Args {
    team: Team,
    options: Options,
    start_timeout: Duration,
}

fn parse_args() -> Result<Args, String> {
    let mut team = std::env::var("MATRIX_TEAM").ok();
    let mut options = Options::from_env().map_err(|e| e.to_string())?;
    let mut start_timeout = 60.0;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        let (key, inline) = match arg.split_once('=') {
            Some((k, v)) => (k.to_string(), Some(v.to_string())),
            None => (arg.clone(), None),
        };
        if key == "-h" || key == "--help" {
            return Err("usage: match_starter --team yellow|blue [--command-port N] [--camera-port N] [--start-timeout S]".into());
        }
        let value = match inline.or_else(|| args.next()) {
            Some(v) => v,
            None => return Err(format!("{key} needs a value")),
        };
        let port = |v: &str| v.parse::<u16>().map_err(|_| format!("{key}: invalid port {v}"));
        match key.as_str() {
            "--team" => team = Some(value),
            "--command-port" => options.command_port = Some(port(&value)?),
            "--camera-port" => options.camera_port = Some(port(&value)?),
            "--start-timeout" => start_timeout = value.parse().map_err(|_| format!("invalid timeout {value}"))?,
            _ => return Err(format!("unknown argument {key}")),
        }
    }
    let team = team.ok_or("--team is required (or MATRIX_TEAM)")?.parse().map_err(|e: match_sdk::Error| e.to_string())?;
    Ok(Args { team, options, start_timeout: Duration::from_secs_f64(start_timeout) })
}

fn main_inner(args: Args) -> match_sdk::Result<i32> {
    let robot = MatchRobot::connect(args.team, args.options)?;
    log("INFO", format!("team {}, marker {}, sensors {:?}", args.team, robot.marker_id(), robot.inventory()));
    robot.ready()?;
    robot.wait_started(args.start_timeout, Duration::from_millis(50))?;
    let mut starter = Starter::new(&robot).map_err(|e| match e {
        Stop::Sdk(e) => e,
        Stop::MatchOver(m) => match_sdk::Error::Simulator(m),
    })?;
    starter.run()
}

fn main() {
    let args = match parse_args() {
        Ok(args) => args,
        Err(message) => {
            eprintln!("{message}");
            std::process::exit(2);
        }
    };
    let code = match main_inner(args) {
        Ok(code) => code,
        Err(e) => {
            log("ERROR", e);
            1
        }
    };
    std::process::exit(code);
}

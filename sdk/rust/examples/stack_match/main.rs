//! Whole-stack autonomous match in Rust: port of the Python reference program `autonomy.program` playing
//! `autonomy/stack_match.py` (the strategy that scores 42 points: five quarry stacks carried whole to five walls).
//!
//!     cargo build --release --features vision --example stack_match
//!     target/release/examples/stack_match --team yellow --config autonomy/configs/stack_fast.json
//!
//! Same inputs as the Python program (the public SDK only: sensors, actuation, match clock, actuator feedback),
//! same run configuration files, same code for both teams (team frame).

mod config;
mod control;
mod controller;
mod estimator;
mod field;
mod geometry;
mod interface;
mod lidar;
mod log;
mod navigation;
mod odometry;
mod strategy;

use std::path::PathBuf;
use std::rc::Rc;
use std::str::FromStr;
use std::time::Duration;

use match_sdk::{MatchRobot, Options, Team};

use crate::config::RunConfig;
use crate::controller::Controller;
use crate::interface::RobotInterface;
use crate::log::Log;

struct Args {
    team: Team,
    options: Options,
    config: Option<PathBuf>,
    log: Option<PathBuf>,
    metrics: Option<PathBuf>,
    start_timeout: Duration,
}

const USAGE: &str = "usage: stack_match --team yellow|blue [--command-port N] [--camera-port N] [--config FILE] \
[--log FILE.jsonl] [--metrics FILE.json] [--start-timeout S]";

fn parse_args() -> Result<Args, String> {
    let mut options = Options::from_env().map_err(|e| e.to_string())?;
    options.timeout = Duration::from_secs(10);
    let mut team = std::env::var("MATRIX_TEAM").ok().filter(|v| !v.is_empty());
    let (mut config, mut log, mut metrics) = (None, None, None);
    let mut start_timeout = Duration::from_secs(60);
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        let mut value = || it.next().ok_or_else(|| format!("{arg} needs a value\n{USAGE}"));
        match arg.as_str() {
            "--team" => team = Some(value()?),
            "--command-port" => options.command_port = Some(value()?.parse().map_err(|_| "bad --command-port")?),
            "--camera-port" => options.camera_port = Some(value()?.parse().map_err(|_| "bad --camera-port")?),
            "--config" => config = Some(PathBuf::from(value()?)),
            "--log" => log = Some(PathBuf::from(value()?)),
            "--metrics" => metrics = Some(PathBuf::from(value()?)),
            "--start-timeout" => start_timeout = Duration::from_secs_f64(value()?.parse().map_err(|_| "bad --start-timeout")?),
            "--print-plan" => {
                let run_cfg = RunConfig::load(config.as_deref())?;
                let mut s = strategy::StackStrategy::new(run_cfg.strategy, run_cfg.plan, Log::default());
                println!("{}", s.describe_plan());
                std::process::exit(0);
            }
            "-h" | "--help" => return Err(USAGE.into()),
            other => return Err(format!("unknown argument {other}\n{USAGE}")),
        }
    }
    let team = Team::from_str(&team.ok_or_else(|| format!("--team or MATRIX_TEAM is required\n{USAGE}"))?).map_err(|e| e.to_string())?;
    Ok(Args { team, options, config, log, metrics, start_timeout })
}

fn run(args: Args) -> Result<(), String> {
    let run_cfg = RunConfig::load(args.config.as_deref())?;
    if run_cfg.strategy.grasp_policy != "simulated_holding" {
        return Err("only the simulated_holding grasp policy is ported".into());
    }
    control::set_bridge_limits(run_cfg.bridge_limits.0, run_cfg.bridge_limits.1);
    let log = match &args.log {
        Some(path) => Log::to_file(path).map_err(|e| format!("{}: {e}", path.display()))?,
        None => Log::default(),
    };
    let robot = MatchRobot::connect(args.team, args.options).map_err(|e| e.to_string())?;
    eprintln!("[stack_match] team {} marker {} sensors {:?}", args.team, robot.marker_id(), robot.inventory());
    let robot = Rc::new(RobotInterface::new(robot));
    let mut controller = Controller::new(robot, run_cfg, log).map_err(|e| e.to_string())?;
    let out = controller.run(400.0, args.start_timeout);
    let s = &controller.strategy;
    let summary = serde_json::json!({
        "final_state": s.state.name(),
        "strategy": s.result,
        "counts": controller.counts,
        "pump_dropped": controller.pump_dropped,
        "loop": {"ticks": controller.ticks, "mean_busy_ms": 1000.0 * controller.tick_total_s / controller.ticks.max(1) as f64,
                 "max_busy_ms": 1000.0 * controller.tick_max_s},
    });
    eprintln!(
        "[stack_match] finished: state {} stacks placed {} stones placed {} failure {}",
        s.state.name(),
        s.result.stacks_placed,
        s.result.stones_placed,
        s.result.first_failure.as_ref().map_or("none".into(), |f| f.to_string())
    );
    if let Some(path) = &args.metrics {
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        std::fs::write(path, serde_json::to_string_pretty(&summary).unwrap_or_default()).map_err(|e| format!("{}: {e}", path.display()))?;
    }
    out.map_err(|e| e.to_string())
}

fn main() {
    let args = match parse_args() {
        Ok(a) => a,
        Err(m) => {
            eprintln!("{m}");
            std::process::exit(2);
        }
    };
    if let Err(e) = run(args) {
        eprintln!("[stack_match] ERROR {e}");
        std::process::exit(1);
    }
}

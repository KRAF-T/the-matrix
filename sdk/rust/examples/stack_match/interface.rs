//! Controller-facing facade over `MatchRobot` and the gripper sequencer (ports of `autonomy/interface.py` and
//! `autonomy/manipulation.py`).
//!
//! Every response carries the match clock and the actuator feedback; the facade keeps the last ones, so one bridge
//! round trip per tick suffices. A response that contains ground truth is refused.

use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;

use match_sdk::{GripperCommand, MatchRobot, MatchStatus};

use crate::log::Log;

const FORBIDDEN_RESPONSE_KEYS: [&str; 3] = ["odometry", "evaluation", "camera_truth"];

#[derive(Debug, Clone, Copy)]
pub struct MatchClock {
    pub time_s: f64,
    pub ended: bool,
}

#[derive(Debug, Clone)]
pub struct GripperFeedback {
    pub height_m: f64,
    pub target_height_m: f64,
    pub status: String,
    /// Simulated abstraction (a real robot needs a presence sensor).
    pub holding: bool,
}

pub struct RobotInterface {
    pub robot: MatchRobot,
    last_clock: RefCell<Option<MatchClock>>,
    last_gripper: RefCell<Option<GripperFeedback>>,
}

impl RobotInterface {
    pub fn new(robot: MatchRobot) -> Self {
        Self { robot, last_clock: RefCell::new(None), last_gripper: RefCell::new(None) }
    }

    fn record(&self, status: match_sdk::Result<MatchStatus>) -> match_sdk::Result<MatchStatus> {
        let status = status?;
        if let Some(obj) = status.raw.as_object() {
            if let Some(key) = FORBIDDEN_RESPONSE_KEYS.iter().find(|k| obj.contains_key(**k)) {
                return Err(match_sdk::Error::Protocol(format!("simulator response leaked {key}")));
            }
        }
        *self.last_clock.borrow_mut() = Some(MatchClock { time_s: status.time_s, ended: status.ended });
        let g = &status.gripper;
        *self.last_gripper.borrow_mut() =
            Some(GripperFeedback { height_m: g.height_m, target_height_m: g.target_height_m, status: g.status.clone(), holding: g.holding });
        Ok(status)
    }

    pub fn start(&self) -> match_sdk::Result<()> {
        self.record(self.robot.ready()).map(|_| ())
    }

    /// Block (wall clock) until both controllers are ready and the clock runs.
    pub fn wait_started(&self, timeout: Duration) -> match_sdk::Result<()> {
        self.record(self.robot.wait_started(timeout, Duration::from_millis(50))).map(|_| ())
    }

    pub fn drive(&self, forward: f64, right: f64, turn: f64) -> match_sdk::Result<()> {
        self.record(self.robot.drive(forward, right, turn)).map(|_| ())
    }

    pub fn stop(&self) -> match_sdk::Result<()> {
        self.record(self.robot.stop()).map(|_| ())
    }

    pub fn gripper(&self, command: GripperCommand) -> match_sdk::Result<()> {
        self.record(self.robot.gripper(command)).map(|_| ())
    }

    pub fn status(&self) -> match_sdk::Result<MatchClock> {
        self.record(self.robot.status())?;
        Ok(self.last_clock().expect("clock just recorded"))
    }

    pub fn last_clock(&self) -> Option<MatchClock> {
        *self.last_clock.borrow()
    }

    pub fn gripper_feedback(&self) -> Option<GripperFeedback> {
        self.last_gripper.borrow().clone()
    }
}

// -- gripper sequencing ------------------------------------------------------------------------------------------

pub const GRASPED: &str = "pierre saisie";
pub const NO_STONE: &str = "aucune pierre alignée";
pub const JAWS_BLOCKED: &str = "mors bloqués";
pub const LIFT_BLOCKED: &str = "levage bloqué";

fn level_height(command: GripperCommand) -> Option<f64> {
    Some(match command {
        GripperCommand::Level1 => 0.055,
        GripperCommand::Level2 => 0.165,
        GripperCommand::Level3 => 0.275,
        GripperCommand::Lift => 0.2825,
        GripperCommand::LiftStack => 0.065,
        _ => return None,
    })
}

pub fn level_command(level: usize) -> GripperCommand {
    match level.clamp(1, 3) {
        1 => GripperCommand::Level1,
        2 => GripperCommand::Level2,
        _ => GripperCommand::Level3,
    }
}

#[derive(Debug, Clone)]
pub struct GripperAction {
    pub command: GripperCommand,
    pub issued_at: f64,
    pub timeout_s: f64,
    pub done: bool,
    pub success: bool,
    pub detail: String,
}

/// Gripper actions with explicit actuator feedback (`simulated_holding` grasp policy).
pub struct GripperSequencer {
    pub robot: Rc<RobotInterface>,
    tol: f64,
    pub action: Option<GripperAction>,
    log: Log,
}

impl GripperSequencer {
    pub fn new(robot: Rc<RobotInterface>, log: Log) -> Self {
        Self { robot, tol: 0.002, action: None, log }
    }

    pub fn issue(&mut self, command: GripperCommand, now: f64, timeout_s: f64) {
        if let Err(e) = self.robot.gripper(command) {
            self.log.event("bridge_error", serde_json::json!({"t": now, "command": command.as_str(), "error": e.to_string()}));
        }
        self.action = Some(GripperAction { command, issued_at: now, timeout_s, done: false, success: false, detail: String::new() });
        self.log.event("gripper", serde_json::json!({"t": now, "command": command.as_str()}));
    }

    pub fn poll(&mut self, now: f64) -> Option<&GripperAction> {
        let fb = self.robot.gripper_feedback();
        let a = self.action.as_mut()?;
        if a.done {
            return Some(a);
        }
        let Some(fb) = fb else { return Some(a) };
        let elapsed = now - a.issued_at;
        if let Some(h) = level_height(a.command) {
            if (fb.height_m - h).abs() <= self.tol {
                (a.done, a.success, a.detail) = (true, true, fb.status.clone());
            } else if (fb.status == LIFT_BLOCKED || fb.status == JAWS_BLOCKED) && elapsed > 0.3 {
                (a.done, a.success, a.detail) = (true, false, fb.status.clone());
            }
        } else if a.command == GripperCommand::Close {
            if fb.status == GRASPED || fb.holding {
                (a.done, a.success, a.detail) = (true, true, fb.status.clone());
            } else if (fb.status == NO_STONE || fb.status == JAWS_BLOCKED) && elapsed > 0.05 {
                (a.done, a.success, a.detail) = (true, false, fb.status.clone());
            }
        } else if a.command == GripperCommand::Open && elapsed >= 0.4 && !fb.holding {
            (a.done, a.success, a.detail) = (true, true, fb.status.clone());
        }
        if !a.done && elapsed > a.timeout_s {
            (a.done, a.success, a.detail) = (true, false, format!("timeout ({})", fb.status));
        }
        if a.done {
            self.log.event(
                "gripper_done",
                serde_json::json!({"t": now, "command": a.command.as_str(), "success": a.success, "detail": a.detail,
                                   "height": fb.height_m, "holding": fb.holding}),
            );
        }
        Some(a)
    }

    pub fn busy(&self) -> bool {
        self.action.as_ref().is_some_and(|a| !a.done)
    }
}

//! Right-handed, centre-origin field frames in metres and radians (same as `match_sdk.frames`).
//!
//! World axes use the sensor-foundations convention: +X is Godot -Z, +Y is Godot -X, +Z is up.
//! Yellow team coordinates coincide with world coordinates; blue coordinates are rotated by pi
//! about +Z. This is a rotation, not a mirror.

use std::f64::consts::PI;
use std::fmt;
use std::str::FromStr;

use crate::error::Error;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Team {
    Yellow,
    Blue,
}

impl Team {
    pub fn as_str(self) -> &'static str {
        match self {
            Team::Yellow => "yellow",
            Team::Blue => "blue",
        }
    }

    /// ArUco ID of the team's identification plate (simulated assignment: yellow 6, blue 1).
    pub fn marker_id(self) -> u32 {
        match self {
            Team::Yellow => 6,
            Team::Blue => 1,
        }
    }

    /// Port the supervisor assigned to this process (`MATRIX_COMMAND_PORT` / `MATRIX_CAMERA_PORT`, honoured only when
    /// `MATRIX_TEAM` names this team), so that parallel matches on one machine never share the default ports.
    fn supervised_port(self, variable: &str) -> Option<u16> {
        if std::env::var("MATRIX_TEAM").ok().as_deref() != Some(self.as_str()) {
            return None;
        }
        std::env::var(variable).ok()?.parse().ok()
    }

    pub(crate) fn default_command_port(self) -> u16 {
        if let Some(port) = self.supervised_port("MATRIX_COMMAND_PORT") {
            return port;
        }
        match self {
            Team::Yellow => 8766,
            Team::Blue => 8767,
        }
    }

    pub(crate) fn default_camera_port(self) -> u16 {
        if let Some(port) = self.supervised_port("MATRIX_CAMERA_PORT") {
            return port;
        }
        match self {
            Team::Yellow => 8765,
            Team::Blue => 8768,
        }
    }
}

impl fmt::Display for Team {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

impl FromStr for Team {
    type Err = Error;

    fn from_str(s: &str) -> Result<Self, Error> {
        match s {
            "yellow" => Ok(Team::Yellow),
            "blue" => Ok(Team::Blue),
            _ => Err(Error::InvalidArgument("team must be yellow or blue".into())),
        }
    }
}

fn normalize(yaw: f64) -> f64 {
    yaw.sin().atan2(yaw.cos())
}

pub fn team_to_world(point: [f64; 3], team: Team) -> [f64; 3] {
    let [x, y, z] = point;
    match team {
        Team::Yellow => [x, y, z],
        Team::Blue => [-x, -y, z],
    }
}

pub fn world_to_team(point: [f64; 3], team: Team) -> [f64; 3] {
    team_to_world(point, team)
}

pub fn team_yaw_to_world(yaw: f64, team: Team) -> f64 {
    normalize(yaw + if team == Team::Blue { PI } else { 0.0 })
}

pub fn world_yaw_to_team(yaw: f64, team: Team) -> f64 {
    normalize(yaw - if team == Team::Blue { PI } else { 0.0 })
}

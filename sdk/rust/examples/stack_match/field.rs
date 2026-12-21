//! Static Eurobot 2027 field map in the team frame (port of `autonomy/field.py`, the parts the stack match uses).
//!
//! The team frame is the world frame for yellow and the world rotated by pi about +Z for blue, so the same map
//! serves both teams; only inputs fixed in the *world* (the LiDAR landmarks) are converted.

use std::f64::consts::PI;
use std::sync::OnceLock;

use match_sdk::Team;

use crate::geometry::{circle_polygon, polygon_inside, polygons_overlap, rect_polygon, Polygon, Pose2D};

pub const TABLE_X: (f64, f64) = (-1.0, 1.0);
pub const TABLE_Y: (f64, f64) = (-1.5, 1.5);
pub const STONE_LENGTH: f64 = 0.320;
pub const STONE_WIDTH: f64 = 0.110;
pub const STONE_LEVEL_CENTER_Z: [f64; 3] = [0.055, 0.165, 0.275];
/// Nominal stone centre ahead of robot_base when grasped.
pub const GRIPPER_REACH_M: f64 = 0.25;
/// Known initial pose (team frame).
pub const YELLOW_START_POSE: Pose2D = Pose2D::new(0.0, 1.16, PI / 2.0);
/// Robot footprint in robot_base, open jaws included.
pub const ROBOT_FOOTPRINT_LOCAL: [(f64, f64); 4] = [(0.29, 0.178), (-0.15, 0.178), (-0.15, -0.178), (0.29, -0.178)];

#[derive(Debug, Clone)]
pub struct Zone {
    pub name: String,
    #[allow(dead_code)]
    pub kind: &'static str,
    pub polygon: Polygon,
    pub center: (f64, f64),
}

impl Zone {
    pub fn overlaps(&self, footprint: &[(f64, f64)]) -> bool {
        polygons_overlap(footprint, &self.polygon)
    }

    pub fn contains(&self, footprint: &[(f64, f64)]) -> bool {
        polygon_inside(footprint, &self.polygon)
    }

    /// Yaw of the zone's long axis (walls).
    pub fn axis_yaw(&self) -> f64 {
        let p = &self.polygon;
        (p[0].1 - p[1].1).atan2(p[0].0 - p[1].0)
    }
}

fn wall(name: &str, cx: f64, cy: f64, yaw: f64) -> Zone {
    Zone { name: name.into(), kind: "wall", polygon: rect_polygon(cx, cy, 0.400, 0.200, yaw), center: (cx, cy) }
}

fn tower(name: &str, cx: f64, cy: f64) -> Zone {
    Zone { name: name.into(), kind: "tower", polygon: circle_polygon(cx, cy, 0.100, 32), center: (cx, cy) }
}

pub fn construction_zones() -> &'static [Zone] {
    static ZONES: OnceLock<Vec<Zone>> = OnceLock::new();
    ZONES.get_or_init(|| {
        vec![
            wall("wall_centre", 0.0, 0.65, 0.0),
            wall("wall_back", 0.60, 1.25, PI / 2.0),
            wall("wall_front", -0.60, 1.25, PI / 2.0),
            wall("wall_diag_back", 0.4292, 0.8207, PI / 4.0),
            wall("wall_diag_front", -0.4293, 0.8207, -PI / 4.0),
            tower("tower_back_outer", 0.60, 1.00),
            tower("tower_back_inner", 0.25, 0.65),
            tower("tower_front_outer", -0.60, 1.00),
            tower("tower_front_inner", -0.25, 0.65),
        ]
    })
}

pub fn zone(name: &str) -> &'static Zone {
    construction_zones().iter().find(|z| z.name == name).unwrap_or_else(|| panic!("unknown zone {name}"))
}

pub fn throne_room() -> &'static Zone {
    static THRONE: OnceLock<Zone> = OnceLock::new();
    THRONE.get_or_init(|| Zone {
        name: "throne_yellow".into(),
        kind: "throne",
        polygon: rect_polygon(0.0, 1.25, 0.500, 0.500, 0.0),
        center: (0.0, 1.25),
    })
}

#[derive(Debug, Clone)]
pub struct Quarry {
    pub name: String,
    pub center: (f64, f64),
    /// Team-frame yaw of the stones' 320 mm axis.
    pub long_axis_yaw: f64,
}

fn make_quarry(name: String, gx: f64, gz: f64, godot_heading: f64) -> Quarry {
    let (x, y) = (-gz, -gx);
    let (lx, lz) = (godot_heading.cos(), -godot_heading.sin());
    Quarry { name, center: (x, y), long_axis_yaw: (-lx).atan2(-lz) }
}

/// Nominal quarry layout (rules figure 8, as placed in the simulated scene).
pub fn quarries() -> &'static [Quarry] {
    static QUARRIES: OnceLock<Vec<Quarry>> = OnceLock::new();
    QUARRIES.get_or_init(|| {
        let side = |s: f64| if s > 0.0 { "front" } else { "back" };
        let mut out: Vec<Quarry> =
            [1.0, -1.0].iter().map(|&s| make_quarry(format!("q_center_{}", side(s)), 0.0, s * 0.50, PI / 2.0)).collect();
        for s in [1.0, -1.0] {
            for x in [-1.08, -0.465, 0.465, 1.08] {
                out.push(make_quarry(format!("q_{:+.3}_{}", x, side(s)), x, s * 0.92, 0.0));
            }
        }
        out
    })
}

pub fn quarry(name: &str) -> &'static Quarry {
    quarries().iter().find(|q| q.name == name).unwrap_or_else(|| panic!("unknown quarry {name}"))
}

pub fn robot_footprint(pose: &Pose2D) -> Polygon {
    ROBOT_FOOTPRINT_LOCAL.iter().map(|&(x, y)| pose.compose(x, y)).collect()
}

pub fn stone_footprint(cx: f64, cy: f64, long_axis_yaw: f64) -> Polygon {
    rect_polygon(cx, cy, STONE_LENGTH, STONE_WIDTH, long_axis_yaw)
}

pub fn inside_table(x: f64, y: f64, margin: f64) -> bool {
    TABLE_X.0 + margin <= x && x <= TABLE_X.1 - margin && TABLE_Y.0 + margin <= y && y <= TABLE_Y.1 - margin
}

/// Fixed LiDAR landmark: name, centre (x, y) and half extents, axis-aligned.
#[derive(Debug, Clone)]
pub struct Landmark {
    pub name: &'static str,
    pub x: f64,
    pub y: f64,
    pub hx: f64,
    pub hy: f64,
}

/// Camera beacon stands outside the table, world frame.
const LIDAR_LANDMARKS: [(&str, f64, f64, f64, f64); 2] =
    [("central_mast", 1.17, -0.11, 0.0215, 0.0225), ("lateral_mast", -0.72, -1.65, 0.020, 0.019)];

/// Fixed LiDAR landmarks in the team frame (a rotation by pi for blue; half extents unchanged).
pub fn team_landmarks(team: Team) -> Vec<Landmark> {
    let k = if team == Team::Blue { -1.0 } else { 1.0 };
    LIDAR_LANDMARKS.iter().map(|&(name, x, y, hx, hy)| Landmark { name, x: k * x, y: k * y, hx, hy }).collect()
}

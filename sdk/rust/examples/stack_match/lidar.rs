//! LiDAR obstacle perception, stopping zones and landmark localisation (port of `autonomy/lidar.py`).

use std::f64::consts::PI;

use match_sdk::contracts::LidarScan;
use serde::Deserialize;

use crate::field::{inside_table, Landmark};
use crate::geometry::Pose2D;

#[derive(Debug, Clone, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct LidarConfig {
    pub self_radius_m: f64,
    pub table_margin_m: f64,
    pub cluster_gap_m: f64,
    pub min_cluster_points: usize,
    pub confirm_scans: u32,
    pub association_m: f64,
    pub forget_scans: u32,
    pub blind_sectors_rad: Vec<(f64, f64)>,
    pub half_width_m: f64,
    pub front_m: f64,
    pub rear_m: f64,
    pub margin_m: f64,
    pub reaction_s: f64,
    pub decel_m_s2: f64,
    pub min_lookahead_m: f64,
    pub obstacle_inflation_m: f64,
    pub self_box: (f64, f64, f64, f64),
}

impl Default for LidarConfig {
    fn default() -> Self {
        Self {
            self_radius_m: 0.20,
            table_margin_m: 0.03,
            cluster_gap_m: 0.06,
            min_cluster_points: 2,
            confirm_scans: 2,
            association_m: 0.15,
            forget_scans: 3,
            blind_sectors_rad: Vec::new(),
            half_width_m: 0.18,
            front_m: 0.29,
            rear_m: 0.15,
            margin_m: 0.08,
            reaction_s: 0.35,
            decel_m_s2: 0.8,
            min_lookahead_m: 0.10,
            obstacle_inflation_m: 0.15,
            self_box: (-0.17, 0.42, -0.20, 0.20),
        }
    }
}

/// (x, y, radius, points) of one cluster.
pub type Cluster = (f64, f64, f64, usize);

#[derive(Debug, Clone)]
pub struct Obstacle {
    pub track_id: u64,
    pub x: f64,
    pub y: f64,
    pub radius: f64,
    pub points: usize,
    pub seen: u32,
    pub missed: u32,
    pub last_time: f64,
}

pub struct LidarPerception {
    pub cfg: LidarConfig,
    pub tracks: Vec<Obstacle>,
    next_id: u64,
    pub scans: u64,
    pub outside_clusters: Vec<Cluster>,
    pub last_points: usize,
    last_sequence: Option<u64>,
    pub gaps: u64,
}

impl LidarPerception {
    pub fn new(cfg: LidarConfig) -> Self {
        Self { cfg, tracks: Vec::new(), next_id: 0, scans: 0, outside_clusters: Vec::new(), last_points: 0, last_sequence: None, gaps: 0 }
    }

    /// Valid points of one scan in the team frame (each point with the pose at its own time), with their indices.
    fn scan_points(&self, scan: &LidarScan, pose_at: &dyn Fn(f64) -> Pose2D) -> (Vec<(f64, f64)>, Vec<usize>) {
        let d = &scan.distances_m;
        let n = d.len();
        let lo = scan.min_range_m.max(self.cfg.self_radius_m);
        let (bx0, bx1, by0, by1) = self.cfg.self_box;
        let mut idx = Vec::new();
        let mut local = Vec::new();
        #[allow(clippy::needless_range_loop)]
        for i in 0..n {
            let di = d[i];
            let mut valid = if scan.valid_points.len() == n { scan.valid_points[i] } else { di > 0.0 };
            valid &= di >= lo && di <= scan.max_range_m && di.is_finite();
            let ang = scan.angle_min_rad + i as f64 * scan.angle_increment_rad;
            for &(a0, a1) in &self.cfg.blind_sectors_rad {
                let span = (a1 - a0).rem_euclid(2.0 * PI);
                valid &= (-ang - a0).rem_euclid(2.0 * PI) > span;
            }
            let (lx, ly) = (di * ang.cos(), di * ang.sin());
            valid &= !(lx >= bx0 && lx <= bx1 && ly >= by0 && ly <= by1);
            if valid {
                idx.push(i);
                local.push((lx, ly));
            }
        }
        let offsets: Vec<f64> = if scan.point_time_offsets_s.len() == n { idx.iter().map(|&i| scan.point_time_offsets_s[i]).collect() } else { vec![0.0; idx.len()] };
        let times: Vec<f64> = offsets.iter().map(|o| scan.start_time_s + o).collect();
        let mut world = vec![(0.0, 0.0); idx.len()];
        // Group by unique (rounded) timestamps to limit pose queries.
        let mut unique: Vec<f64> = times.iter().map(|t| (t * 1e4).round_ties_even() / 1e4).collect();
        unique.sort_by(f64::total_cmp);
        unique.dedup();
        for t in unique {
            let p = pose_at(t);
            let (s, c) = p.yaw.sin_cos();
            for k in 0..idx.len() {
                if (times[k] - t).abs() < 5e-5 {
                    let (lx, ly) = local[k];
                    world[k] = (p.x + c * lx - s * ly, p.y + s * lx + c * ly);
                }
            }
        }
        (world, idx)
    }

    pub fn process(&mut self, scan: &LidarScan, pose_at: &dyn Fn(f64) -> Pose2D) -> Vec<Cluster> {
        let seq = scan.metadata.sequence;
        if self.last_sequence.is_some_and(|last| seq != last + 1) {
            self.gaps += 1;
        }
        self.last_sequence = Some(seq);
        let (world, idx) = self.scan_points(scan, pose_at);
        let keep: Vec<bool> = world.iter().map(|&(x, y)| inside_table(x, y, self.cfg.table_margin_m)).collect();
        let pick = |want: bool| -> (Vec<(f64, f64)>, Vec<usize>) {
            let mut w = Vec::new();
            let mut i = Vec::new();
            for k in 0..world.len() {
                if keep[k] == want {
                    w.push(world[k]);
                    i.push(idx[k]);
                }
            }
            (w, i)
        };
        let (out_w, out_i) = pick(false);
        self.outside_clusters = self.cluster(&out_w, &out_i);
        let (in_w, in_i) = pick(true);
        self.last_points = in_w.len();
        let clusters = self.cluster(&in_w, &in_i);
        self.track(&clusters, scan.end_time_s);
        self.scans += 1;
        clusters
    }

    fn cluster(&self, world: &[(f64, f64)], idx: &[usize]) -> Vec<Cluster> {
        if world.is_empty() {
            return Vec::new();
        }
        let dist = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
        let mut clusters: Vec<Vec<usize>> = Vec::new();
        let mut current = vec![0];
        for k in 1..world.len() {
            let adjacent = idx[k] as i64 - idx[k - 1] as i64 <= 3;
            if adjacent && dist(world[k], world[k - 1]) < self.cfg.cluster_gap_m {
                current.push(k);
            } else {
                clusters.push(std::mem::replace(&mut current, vec![k]));
            }
        }
        clusters.push(current);
        // Wrap-around merge.
        if clusters.len() > 1 {
            let first = world[clusters[0][0]];
            let last = world[*clusters.last().unwrap().last().unwrap()];
            if dist(first, last) < self.cfg.cluster_gap_m {
                let mut tail = clusters.pop().unwrap();
                tail.extend_from_slice(&clusters[0]);
                clusters[0] = tail;
            }
        }
        let mut out = Vec::new();
        for c in clusters {
            if c.len() < self.cfg.min_cluster_points {
                continue;
            }
            let n = c.len() as f64;
            let cx = c.iter().map(|&k| world[k].0).sum::<f64>() / n;
            let cy = c.iter().map(|&k| world[k].1).sum::<f64>() / n;
            let r = c.iter().map(|&k| dist(world[k], (cx, cy))).fold(f64::NEG_INFINITY, f64::max) + 0.02;
            out.push((cx, cy, r, c.len()));
        }
        out
    }

    fn track(&mut self, clusters: &[Cluster], t: f64) {
        let mut used = vec![false; clusters.len()];
        for tr in &mut self.tracks {
            let mut best = None;
            let mut bd = self.cfg.association_m;
            for (k, &(x, y, _, _)) in clusters.iter().enumerate() {
                if used[k] {
                    continue;
                }
                let dd = (x - tr.x).hypot(y - tr.y);
                if dd < bd {
                    best = Some(k);
                    bd = dd;
                }
            }
            match best {
                None => tr.missed += 1,
                Some(k) => {
                    used[k] = true;
                    (tr.x, tr.y, tr.radius, tr.points) = clusters[k];
                    tr.seen += 1;
                    tr.missed = 0;
                    tr.last_time = t;
                }
            }
        }
        for (k, &(x, y, r, n)) in clusters.iter().enumerate() {
            if !used[k] {
                self.tracks.push(Obstacle { track_id: self.next_id, x, y, radius: r, points: n, seen: 1, missed: 0, last_time: t });
                self.next_id += 1;
            }
        }
        let forget = self.cfg.forget_scans;
        self.tracks.retain(|tr| tr.missed < forget);
    }

    pub fn confirmed(&self) -> Vec<&Obstacle> {
        self.tracks.iter().filter(|tr| tr.seen >= self.cfg.confirm_scans && tr.missed == 0).collect()
    }

    /// Robot-frame rectangle swept by the commanded motion.
    pub fn stopping_zone(&self, vx: f64, vy: f64) -> (f64, f64, f64, f64) {
        let cfg = &self.cfg;
        let speed = vx.hypot(vy);
        let look = cfg.min_lookahead_m.max(speed * cfg.reaction_s + speed * speed / (2.0 * cfg.decel_m_s2)) + cfg.margin_m;
        let (mut x0, mut x1) = (-cfg.rear_m - cfg.margin_m, cfg.front_m + cfg.margin_m);
        let (mut y0, mut y1) = (-cfg.half_width_m - cfg.margin_m, cfg.half_width_m + cfg.margin_m);
        if speed > 1e-3 {
            let (ux, uy) = (vx / speed, vy / speed);
            (x0, x1) = (x0.min(x0 + ux * look), x1.max(x1 + ux * look));
            (y0, y1) = (y0.min(y0 + uy * look), y1.max(y1 + uy * look));
        }
        (x0, x1, y0, y1)
    }

    /// Confirmed obstacles intersecting the stopping zone: (track, local x, local y).
    pub fn blocking(&self, pose: &Pose2D, vx: f64, vy: f64, wz: f64) -> Vec<(&Obstacle, f64, f64)> {
        let (x0, x1, y0, y1) = self.stopping_zone(vx, vy);
        let sweep = if wz.abs() > 0.05 { self.cfg.front_m.hypot(self.cfg.half_width_m) + self.cfg.margin_m } else { 0.0 };
        let mut hits = Vec::new();
        for tr in self.confirmed() {
            let (lx, ly) = pose.to_local(tr.x, tr.y);
            let r = tr.radius + self.cfg.obstacle_inflation_m;
            let inside_rect = x0 - r <= lx && lx <= x1 + r && y0 - r <= ly && ly <= y1 + r;
            let closing = lx * vx + ly * vy > 0.0;
            if (inside_rect && closing) || lx.hypot(ly) < sweep + r {
                hits.push((tr, lx, ly));
            }
        }
        hits
    }
}

/// Expected offset of the LiDAR point centroid from the centre of an axis-aligned box seen from (ux, uy).
fn visible_centroid_offset(ux: f64, uy: f64, hx: f64, hy: f64) -> (f64, f64) {
    let d = ux.hypot(uy);
    let (ux, uy) = (ux / d, uy / d);
    let (wx, wy) = (2.0 * hy * ux.abs(), 2.0 * hx * uy.abs());
    let s = wx + wy;
    if s <= 0.0 {
        return (0.0, 0.0);
    }
    (wx * hx.copysign(ux) / s, wy * hy.copysign(uy) / s)
}

#[derive(Debug, Clone)]
pub struct LandmarkFix {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub sigma_xy: f64,
    pub sigma_yaw: f64,
    pub direction: Option<(f64, f64)>,
    pub landmarks: Vec<&'static str>,
    pub residual_m: Vec<f64>,
}

/// Absolute pose correction from LiDAR clusters matching known fixed landmarks.
pub struct LandmarkLocalizer {
    landmarks: Vec<Landmark>,
    min_points: usize,
    max_cluster_radius: f64,
    min_gate_m: f64,
    gate_sigma: f64,
    sigma_xy: f64,
    sigma_yaw: f64,
    period_s: f64,
    last_time: f64,
    pub attempts: u64,
    pub matches: u64,
}

impl LandmarkLocalizer {
    pub fn new(landmarks: Vec<Landmark>) -> Self {
        Self {
            landmarks,
            min_points: 2,
            max_cluster_radius: 0.06,
            min_gate_m: 0.06,
            gate_sigma: 3.0,
            sigma_xy: 0.015,
            sigma_yaw: 0.02,
            period_s: 0.5,
            last_time: -1e9,
            attempts: 0,
            matches: 0,
        }
    }

    pub fn correction(&mut self, clusters: &[Cluster], pose: &Pose2D, sigma_xy: f64, t: f64, sigma_yaw: f64) -> Option<LandmarkFix> {
        if t - self.last_time < self.period_s {
            return None;
        }
        self.attempts += 1;
        // (error, name, landmark x, y, corrected cluster x, y)
        let mut matched: Vec<(f64, &'static str, f64, f64, f64, f64)> = Vec::new();
        for lm in &self.landmarks {
            let rng = (lm.x - pose.x).hypot(lm.y - pose.y);
            let gate = self.min_gate_m.max(self.gate_sigma * sigma_xy.hypot(rng * sigma_yaw));
            let mut best: Option<(f64, &'static str, f64, f64, f64, f64)> = None;
            for &(cx, cy, r, n) in clusters {
                if n < self.min_points || r > self.max_cluster_radius + 0.02 {
                    continue;
                }
                let (ox, oy) = visible_centroid_offset(pose.x - cx, pose.y - cy, lm.hx, lm.hy);
                let (ccx, ccy) = (cx - ox, cy - oy);
                let e = (lm.x - ccx).hypot(lm.y - ccy);
                if e < gate && best.is_none_or(|b| e < b.0) {
                    best = Some((e, lm.name, lm.x, lm.y, ccx, ccy));
                }
            }
            if let Some(b) = best {
                matched.push(b);
            }
        }
        if matched.is_empty() {
            return None;
        }
        self.last_time = t;
        self.matches += 1;
        let mut dyaw = 0.0;
        let mut fix_sigma_yaw = 1e3;
        let (x0, y0) = (pose.x, pose.y);
        if matched.len() >= 2 {
            let (_, _, l1x, l1y, c1x, c1y) = matched[0];
            let (_, _, l2x, l2y, c2x, c2y) = matched[1];
            dyaw = (l2y - l1y).atan2(l2x - l1x) - (c2y - c1y).atan2(c2x - c1x);
            dyaw = dyaw.sin().atan2(dyaw.cos());
            fix_sigma_yaw = self.sigma_yaw;
        }
        let (s, c) = dyaw.sin_cos();
        let shifts: Vec<(f64, f64)> = matched
            .iter()
            .map(|&(_, _, lx, ly, cx, cy)| {
                let (rx, ry) = (cx - x0, cy - y0);
                let (ox, oy) = (x0 + c * rx - s * ry, y0 + s * rx + c * ry);
                (lx - ox, ly - oy)
            })
            .collect();
        let n = shifts.len() as f64;
        let dx = shifts.iter().map(|v| v.0).sum::<f64>() / n;
        let dy = shifts.iter().map(|v| v.1).sum::<f64>() / n;
        let direction = if matched.len() == 1 {
            let (_, _, lx, ly, _, _) = matched[0];
            let r = (lx - x0).hypot(ly - y0);
            Some(((lx - x0) / r, (ly - y0) / r))
        } else {
            None
        };
        Some(LandmarkFix {
            x: pose.x + dx,
            y: pose.y + dy,
            yaw: pose.yaw + dyaw,
            sigma_xy: self.sigma_xy,
            sigma_yaw: fix_sigma_yaw,
            direction,
            landmarks: matched.iter().map(|m| m.1).collect(),
            residual_m: matched.iter().map(|m| m.0).collect(),
        })
    }
}

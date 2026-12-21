//! Static + dynamic obstacle avoidance: grid A* with visibility smoothing (port of `autonomy/navigation.py`).

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use crate::field::{TABLE_X, TABLE_Y};
use crate::geometry::np_arange;

#[derive(Debug, Clone, Copy)]
pub enum Obstacle {
    Rect { cx: f64, cy: f64, length: f64, width: f64, yaw: f64 },
    Disc { cx: f64, cy: f64, r: f64 },
}

/// Distance from (x, y) to the nearest obstacle (1e9 without obstacles).
pub fn distance_field(x: f64, y: f64, obstacles: &[Obstacle]) -> f64 {
    let mut d = 1e9f64;
    for o in obstacles {
        let v = match *o {
            Obstacle::Disc { cx, cy, r } => (x - cx).hypot(y - cy) - r,
            Obstacle::Rect { cx, cy, length, width, yaw } => {
                let (s, c) = yaw.sin_cos();
                let lx = c * (x - cx) + s * (y - cy);
                let ly = -s * (x - cx) + c * (y - cy);
                (lx.abs() - length / 2.0).max(0.0).hypot((ly.abs() - width / 2.0).max(0.0))
            }
        };
        d = d.min(v);
    }
    d
}

pub struct GridPlanner {
    res: f64,
    xs: Vec<f64>,
    ys: Vec<f64>,
}

/// Heap entry ordered like Python's `heapq` on `(cost, (i, j))` (min-heap).
#[derive(PartialEq)]
struct Entry(f64, (usize, usize));

impl Eq for Entry {}

impl PartialOrd for Entry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Entry {
    fn cmp(&self, other: &Self) -> Ordering {
        other.0.total_cmp(&self.0).then_with(|| other.1.cmp(&self.1))
    }
}

impl GridPlanner {
    pub fn new(res: f64) -> Self {
        Self { res, xs: np_arange(TABLE_X.0, TABLE_X.1 + 1e-9, res), ys: np_arange(TABLE_Y.0, TABLE_Y.1 + 1e-9, res) }
    }

    fn blocked_mask(&self, obstacles: &[Obstacle], radius: f64, border_margin: f64) -> Vec<Vec<bool>> {
        self.xs
            .iter()
            .map(|&x| {
                self.ys
                    .iter()
                    .map(|&y| {
                        distance_field(x, y, obstacles) < radius
                            || x < TABLE_X.0 + border_margin
                            || x > TABLE_X.1 - border_margin
                            || y < TABLE_Y.0 + border_margin
                            || y > TABLE_Y.1 - border_margin
                    })
                    .collect()
            })
            .collect()
    }

    fn idx(&self, x: f64, y: f64) -> (usize, usize) {
        let i = ((x - TABLE_X.0) / self.res).round_ties_even() as i64;
        let j = ((y - TABLE_Y.0) / self.res).round_ties_even() as i64;
        (i.clamp(0, self.xs.len() as i64 - 1) as usize, j.clamp(0, self.ys.len() as i64 - 1) as usize)
    }

    fn free_segment(&self, mask: &[Vec<bool>], a: (f64, f64), b: (f64, f64)) -> bool {
        let n = 2usize.max(((b.0 - a.0).hypot(b.1 - a.1) / (self.res / 2.0)) as usize);
        (0..=n).all(|k| {
            let t = k as f64 / n as f64;
            let (i, j) = self.idx(a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1));
            !mask[i][j]
        })
    }

    /// Waypoints from `start` to `goal` (the last is `goal`); `None` if no path. Cells within `clear_radius` of
    /// the start or the goal are always free.
    pub fn plan(&self, start: (f64, f64), goal: (f64, f64), obstacles: &[Obstacle], radius: f64, border_margin: f64, clear_radius: f64) -> Option<Vec<(f64, f64)>> {
        let mut mask = self.blocked_mask(obstacles, radius, border_margin);
        for (i, &x) in self.xs.iter().enumerate() {
            for (j, &y) in self.ys.iter().enumerate() {
                if (x - start.0).hypot(y - start.1) <= clear_radius || (x - goal.0).hypot(y - goal.1) <= clear_radius {
                    mask[i][j] = false;
                }
            }
        }
        let s = self.idx(start.0, start.1);
        let g = self.idx(goal.0, goal.1);
        if s == g || self.free_segment(&mask, start, goal) {
            return Some(vec![goal]);
        }
        let mut open = BinaryHeap::new();
        open.push(Entry(0.0, s));
        let mut cost: HashMap<(usize, usize), f64> = HashMap::from([(s, 0.0)]);
        let mut parent: HashMap<(usize, usize), (usize, usize)> = HashMap::new();
        // 1.4142, not SQRT_2: same costs (and tie-breaks) as the Python planner.
        #[allow(clippy::approx_constant)]
        const STEPS: [(i64, i64, f64); 8] =
            [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)];
        let (nx, ny) = (self.xs.len() as i64, self.ys.len() as i64);
        while let Some(Entry(_, cur)) = open.pop() {
            if cur == g {
                break;
            }
            for &(di, dj, w) in &STEPS {
                let (a, b) = (cur.0 as i64 + di, cur.1 as i64 + dj);
                if !(0 <= a && a < nx && 0 <= b && b < ny) || mask[a as usize][b as usize] {
                    continue;
                }
                let nb = (a as usize, b as usize);
                let c = cost[&cur] + w;
                if c < *cost.get(&nb).unwrap_or(&1e18) {
                    cost.insert(nb, c);
                    parent.insert(nb, cur);
                    let h = ((nb.0 as f64) - g.0 as f64).hypot((nb.1 as f64) - g.1 as f64);
                    open.push(Entry(c + h, nb));
                }
            }
        }
        if !parent.contains_key(&g) && g != s {
            return None;
        }
        let mut cells = vec![g];
        while *cells.last().unwrap() != s {
            cells.push(parent[cells.last().unwrap()]);
        }
        cells.reverse();
        let mut pts: Vec<(f64, f64)> = cells.iter().map(|&(i, j)| (self.xs[i], self.ys[j])).collect();
        pts[0] = start;
        let last = pts.len() - 1;
        pts[last] = goal;
        let mut out = vec![pts[0]];
        let mut k = 0;
        while k < pts.len() - 1 {
            // greedy line-of-sight smoothing
            let mut nxt = pts.len() - 1;
            while nxt > k + 1 && !self.free_segment(&mask, pts[k], pts[nxt]) {
                nxt -= 1;
            }
            out.push(pts[nxt]);
            k = nxt;
        }
        out.remove(0);
        Some(out)
    }
}

pub fn path_length(start: (f64, f64), pts: &[(f64, f64)]) -> f64 {
    let mut prev = start;
    let mut total = 0.0;
    for &p in pts {
        total += (p.0 - prev.0).hypot(p.1 - prev.1);
        prev = p;
    }
    total
}

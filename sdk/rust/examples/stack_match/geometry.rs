//! Planar geometry helpers (port of `autonomy/geometry.py`). Poses are (x, y, yaw) in metres/radians.

use std::f64::consts::PI;

pub fn wrap(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

/// IEEE remainder of `x` by `y` (Python `math.remainder`).
pub fn remainder(x: f64, y: f64) -> f64 {
    x - (x / y).round_ties_even() * y
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose2D {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

impl Pose2D {
    pub const fn new(x: f64, y: f64, yaw: f64) -> Self {
        Self { x, y, yaw }
    }

    /// Point in this pose's local frame -> parent frame.
    pub fn compose(&self, lx: f64, ly: f64) -> (f64, f64) {
        let (s, c) = self.yaw.sin_cos();
        (self.x + c * lx - s * ly, self.y + s * lx + c * ly)
    }

    #[allow(clippy::wrong_self_convention)]
    pub fn to_local(&self, x: f64, y: f64) -> (f64, f64) {
        let (s, c) = self.yaw.sin_cos();
        let (dx, dy) = (x - self.x, y - self.y);
        (c * dx + s * dy, -s * dx + c * dy)
    }

    pub fn as_list(&self) -> [f64; 3] {
        [self.x, self.y, self.yaw]
    }
}

pub type Polygon = Vec<(f64, f64)>;

/// Corners of a rectangle centred at (cx, cy) with its length along yaw.
pub fn rect_polygon(cx: f64, cy: f64, length: f64, width: f64, yaw: f64) -> Polygon {
    let (s, c) = yaw.sin_cos();
    [(length / 2.0, width / 2.0), (-length / 2.0, width / 2.0), (-length / 2.0, -width / 2.0), (length / 2.0, -width / 2.0)]
        .iter()
        .map(|&(lx, ly)| (cx + c * lx - s * ly, cy + s * lx + c * ly))
        .collect()
}

pub fn circle_polygon(cx: f64, cy: f64, r: f64, n: usize) -> Polygon {
    (0..n).map(|i| {
        let a = 2.0 * PI * i as f64 / n as f64;
        (cx + r * a.cos(), cy + r * a.sin())
    }).collect()
}

pub fn point_in_polygon(x: f64, y: f64, polygon: &[(f64, f64)]) -> bool {
    let mut inside = false;
    let n = polygon.len();
    for i in 0..n {
        let (x1, y1) = polygon[i];
        let (x2, y2) = polygon[(i + 1) % n];
        if (y1 > y) != (y2 > y) {
            let t = (y - y1) / (y2 - y1);
            if x < x1 + t * (x2 - x1) {
                inside = !inside;
            }
        }
    }
    inside
}

fn segments_intersect(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> bool {
    let orient = |p: (f64, f64), q: (f64, f64), r: (f64, f64)| (q.0 - p.0) * (r.1 - p.1) - (q.1 - p.1) * (r.0 - p.0);
    let (o1, o2, o3, o4) = (orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b));
    o1 * o2 < 0.0 && o3 * o4 < 0.0
}

/// True when two simple polygons share any area or boundary crossing.
pub fn polygons_overlap(p: &[(f64, f64)], q: &[(f64, f64)]) -> bool {
    if p.iter().any(|&(x, y)| point_in_polygon(x, y, q)) || q.iter().any(|&(x, y)| point_in_polygon(x, y, p)) {
        return true;
    }
    for i in 0..p.len() {
        for j in 0..q.len() {
            if segments_intersect(p[i], p[(i + 1) % p.len()], q[j], q[(j + 1) % q.len()]) {
                return true;
            }
        }
    }
    false
}

pub fn polygon_inside(inner: &[(f64, f64)], outer: &[(f64, f64)]) -> bool {
    inner.iter().all(|&(x, y)| point_in_polygon(x, y, outer))
}

/// Median as numpy computes it (mean of the two middle values for an even count).
pub fn median(values: &mut [f64]) -> f64 {
    values.sort_by(f64::total_cmp);
    let n = values.len();
    if n == 0 {
        return f64::NAN;
    }
    if n % 2 == 1 {
        values[n / 2]
    } else {
        0.5 * (values[n / 2 - 1] + values[n / 2])
    }
}

/// `numpy.arange(start, stop, step)` bit for bit: numpy fills `start + i * delta` with `delta = (start + step) -
/// start`, as a fused multiply-add on arm64. One ulp matters: it can open or close a one-cell passage of the planner.
pub fn np_arange(start: f64, stop: f64, step: f64) -> Vec<f64> {
    let n = ((stop - start) / step).ceil().max(0.0) as usize;
    let delta = (start + step) - start;
    (0..n)
        .map(|i| match i {
            0 => start,
            1 => start + step,
            _ => (i as f64).mul_add(delta, start),
        })
        .collect()
}

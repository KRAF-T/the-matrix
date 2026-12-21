//! ArUco perception with OpenCV (feature `vision`): Rust port of `autonomy/vision.py`.
//!
//! Same algorithms and parameters as the Python module, through the `opencv` crate: JPEG decoding,
//! `DICT_4X4_50` detection with sub-pixel corner refinement, `solvePnPGeneric(IPPE_SQUARE)` keeping
//! both square-marker solutions, then the geometric stone hypotheses and the beacon localizer.
//!
//! * Stone markers are ID 13, 80 mm, centred on the four large faces of a 320 x 110 x 110 mm stone,
//!   55 mm from its centre. The ID is repeated on every face of every stone, so it is never used as
//!   an identity: stones are hypotheses built from geometry only.
//! * Robot identification plates (ID 6 yellow / ID 1 blue, 70 mm, horizontal, 0.4503 m above the
//!   base) are used by `BeaconLocalizer` from world-mounted cameras.
//! * A hypothesis is accepted only if exactly one PnP solution is consistent with the known face
//!   orientations and clearly better; otherwise it is reported as `Face::Ambiguous` (presence and
//!   level only, never a pose).

use std::collections::HashMap;
use std::f64::consts::PI;
use std::time::Instant;

// OpenCV 5 moved PnP to `geometry` and takes the method as an integer; OpenCV 4 has it in `calib3d`.
opencv::opencv_branch_5! {
    use opencv::geometry as pnp;
    const IPPE_SQUARE: i32 = pnp::SolvePnPMethod::SOLVEPNP_IPPE_SQUARE as i32;
}
opencv::not_opencv_branch_5! {
    use opencv::calib3d as pnp;
    const IPPE_SQUARE: pnp::SolvePnPMethod = pnp::SolvePnPMethod::SOLVEPNP_IPPE_SQUARE;
}
use opencv::core::{self, Mat, Point2d, Point2f, Point3d, Rect, Scalar, Vector};
use opencv::imgcodecs;
use opencv::objdetect;
use opencv::prelude::*;

use crate::contracts::{CameraCalibration, CameraFrame};
use crate::error::{Error, Result};

pub const STONE_MARKER_ID: i32 = 13;
pub const STONE_MARKER_SIZE_M: f64 = 0.080;
pub const STONE_FACE_OFFSET_M: f64 = 0.0552;
pub const ROBOT_TAG_SIZE_M: f64 = 0.070;
pub const ROBOT_TAG_HEIGHT_M: f64 = 0.4503;
pub const LEVEL_Z: [f64; 3] = [0.055, 0.165, 0.275];

pub type Vec3 = [f64; 3];
pub type Mat3 = [[f64; 3]; 3];

impl From<opencv::Error> for Error {
    fn from(e: opencv::Error) -> Self {
        Error::Vision(e.to_string())
    }
}

// -- small linear algebra ---------------------------------------------------------------------------

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: Vec3, k: f64) -> Vec3 {
    [a[0] * k, a[1] * k, a[2] * k]
}

fn mat_vec(m: &Mat3, v: Vec3) -> Vec3 {
    [dot(m[0], v), dot(m[1], v), dot(m[2], v)]
}

fn mat_mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut r = [[0.0; 3]; 3];
    for (i, row) in r.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    r
}

fn column(m: &Mat3, j: usize) -> Vec3 {
    [m[0][j], m[1][j], m[2][j]]
}

/// Median like `numpy.median` (mean of the two middle values for an even count).
fn median(values: &mut [f64]) -> f64 {
    if values.is_empty() {
        return f64::NAN;
    }
    values.sort_by(f64::total_cmp);
    let n = values.len();
    if n % 2 == 1 {
        values[n / 2]
    } else {
        0.5 * (values[n / 2 - 1] + values[n / 2])
    }
}

fn nearest_level(z: f64) -> (usize, f64) {
    LEVEL_Z
        .iter()
        .enumerate()
        .map(|(i, lz)| (i + 1, (z - lz).abs()))
        .fold((0, f64::INFINITY), |best, c| if c.1 < best.1 { c } else { best })
}

/// The camera's `parent_from_optical` as rotation and translation.
fn parent_from_optical(calibration: &CameraCalibration) -> Result<(Mat3, Vec3)> {
    let t = &calibration.parent_from_optical;
    if t.len() != 4 || t.iter().any(|row| row.len() != 4) {
        return Err(Error::Protocol("parent_from_optical must be 4x4".into()));
    }
    let r = [[t[0][0], t[0][1], t[0][2]], [t[1][0], t[1][1], t[1][2]], [t[2][0], t[2][1], t[2][2]]];
    Ok((r, [t[0][3], t[1][3], t[2][3]]))
}

fn transform(rt: &(Mat3, Vec3), r: &Mat3, t: Vec3) -> (Mat3, Vec3) {
    (mat_mul(&rt.0, r), add(mat_vec(&rt.0, t), rt.1))
}

fn intrinsics(calibration: &CameraCalibration) -> Result<(Mat, Mat)> {
    let rows: Vec<Vec<f64>> = calibration.intrinsic_matrix.clone();
    if rows.len() != 3 || rows.iter().any(|r| r.len() != 3) {
        return Err(Error::Protocol("intrinsic_matrix must be 3x3".into()));
    }
    let k = Mat::from_slice_2d(&rows)?;
    let dist = if calibration.distortion_coefficients.is_empty() {
        Mat::default()
    } else {
        Mat::from_slice(&calibration.distortion_coefficients)?.try_clone()?
    };
    Ok((k, dist))
}

// -- detection --------------------------------------------------------------------------------------

/// One PnP solution: `r` is optical_from_marker, `t` the marker centre in the optical frame (m).
#[derive(Debug, Clone, PartialEq)]
pub struct PoseCandidate {
    pub r: Mat3,
    pub t: Vec3,
    pub reprojection_px: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MarkerDetection {
    pub marker_id: i32,
    /// Pixels, ArUco order: top-left, top-right, bottom-right, bottom-left.
    pub corners: [[f64; 2]; 4],
    /// Sorted by reprojection error, best first.
    pub candidates: Vec<PoseCandidate>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct VisionStats {
    pub frames: u64,
    pub detections: u64,
    pub accepted: u64,
    pub ambiguous: u64,
    pub rejected_geometry: u64,
    pub decode_s: f64,
    pub detect_s: f64,
}

pub struct MarkerDetector {
    detector: objdetect::ArucoDetector,
    pub stats: VisionStats,
}

impl MarkerDetector {
    /// `DICT_4X4_50` with `CORNER_REFINE_SUBPIX`, the parameters of the Python detector.
    pub fn new() -> Result<Self> {
        let mut params = objdetect::DetectorParameters::default()?;
        params.set_corner_refinement_method(objdetect::CornerRefineMethod::CORNER_REFINE_SUBPIX as i32);
        let dictionary = objdetect::get_predefined_dictionary(objdetect::PredefinedDictionaryType::DICT_4X4_50)?;
        let detector = objdetect::ArucoDetector::new(&dictionary, &params, objdetect::RefineParameters::new_def()?)?;
        Ok(Self { detector, stats: VisionStats::default() })
    }

    /// Decode a JPEG to an 8-bit grayscale image.
    pub fn decode(&mut self, jpeg: &[u8]) -> Result<Mat> {
        let started = Instant::now();
        let buffer = Vector::<u8>::from_slice(jpeg);
        let image = imgcodecs::imdecode(&buffer, imgcodecs::IMREAD_GRAYSCALE)?;
        self.stats.decode_s += started.elapsed().as_secs_f64();
        if image.empty() {
            return Err(Error::Vision("invalid JPEG image".into()));
        }
        Ok(image)
    }

    pub fn decode_frame(&mut self, frame: &CameraFrame) -> Result<Mat> {
        self.decode(&frame.image)
    }

    /// Detect markers whose ID is in `sizes` (ID → side length in metres) and solve both poses.
    pub fn detect(&mut self, gray: &Mat, calibration: &CameraCalibration, sizes: &HashMap<i32, f64>) -> Result<Vec<MarkerDetection>> {
        let started = Instant::now();
        let mut corners = Vector::<Vector<Point2f>>::new();
        let mut ids = Vector::<i32>::new();
        let mut rejected = Vector::<Vector<Point2f>>::new();
        self.detector.detect_markers(gray, &mut corners, &mut ids, &mut rejected)?;
        let mut out = Vec::new();
        if !ids.is_empty() {
            let (k, dist) = intrinsics(calibration)?;
            for (quad, id) in corners.iter().zip(ids.iter()) {
                let Some(&size) = sizes.get(&id) else { continue };
                if quad.len() != 4 {
                    continue;
                }
                let mut pts = [[0.0; 2]; 4];
                for (i, p) in quad.iter().enumerate() {
                    pts[i] = [p.x as f64, p.y as f64];
                }
                let candidates = square_pose_candidates(&pts, size, &k, &dist)?;
                out.push(MarkerDetection { marker_id: id, corners: pts, candidates });
            }
        }
        self.stats.frames += 1;
        self.stats.detections += out.len() as u64;
        self.stats.detect_s += started.elapsed().as_secs_f64();
        Ok(out)
    }
}

/// Both IPPE solutions for a square marker of side `size`, best reprojection first.
/// An OpenCV failure yields no candidate, as in Python.
pub fn square_pose_candidates(corners: &[[f64; 2]; 4], size: f64, k: &Mat, dist: &Mat) -> Result<Vec<PoseCandidate>> {
    let h = size / 2.0;
    let object = Vector::<Point3d>::from_iter([
        Point3d::new(-h, h, 0.0),
        Point3d::new(h, h, 0.0),
        Point3d::new(h, -h, 0.0),
        Point3d::new(-h, -h, 0.0),
    ]);
    let image = Vector::<Point2d>::from_iter(corners.iter().map(|c| Point2d::new(c[0], c[1])));
    let mut rvecs = Vector::<Mat>::new();
    let mut tvecs = Vector::<Mat>::new();
    let mut errors = Mat::default();
    let solved = pnp::solve_pnp_generic(
        &object,
        &image,
        k,
        dist,
        &mut rvecs,
        &mut tvecs,
        false,
        IPPE_SQUARE,
        &Mat::default(),
        &Mat::default(),
        &mut errors,
    );
    let n = match solved {
        Ok(n) => n.max(0) as usize,
        Err(_) => return Ok(Vec::new()),
    };
    let mut result = Vec::with_capacity(n);
    for i in 0..n.min(rvecs.len()).min(tvecs.len()) {
        let mut rotation = Mat::default();
        pnp::rodrigues_def(&rvecs.get(i)?, &mut rotation)?;
        let mut r = [[0.0; 3]; 3];
        for (row, values) in r.iter_mut().enumerate() {
            for (col, cell) in values.iter_mut().enumerate() {
                *cell = *rotation.at_2d::<f64>(row as i32, col as i32)?;
            }
        }
        let tvec = tvecs.get(i)?;
        let t = [*tvec.at::<f64>(0)?, *tvec.at::<f64>(1)?, *tvec.at::<f64>(2)?];
        let reprojection_px = if errors.empty() { f64::NAN } else { read_scalar(&errors, i)? };
        result.push(PoseCandidate { r, t, reprojection_px });
    }
    result.sort_by(|a, b| a.reprojection_px.total_cmp(&b.reprojection_px));
    Ok(result)
}

/// Element `i` of a reprojection-error array, whatever its depth (OpenCV returns CV_64F or CV_32F).
fn read_scalar(m: &Mat, i: usize) -> Result<f64> {
    let i = i as i32;
    Ok(match m.depth() {
        core::CV_32F => *m.at::<f32>(i)? as f64,
        _ => *m.at::<f64>(i)?,
    })
}

// -- stone hypotheses ------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Face {
    Side,
    Top,
    /// Presence and level only: never used for a pose or for gripper alignment.
    Ambiguous,
}

impl Face {
    pub fn as_str(self) -> &'static str {
        match self {
            Face::Side => "side",
            Face::Top => "top",
            Face::Ambiguous => "ambiguous",
        }
    }
}

/// A stone hypothesis from one marker, in the parent frame of the camera.
#[derive(Debug, Clone, PartialEq)]
pub struct StoneObservation {
    pub camera_id: String,
    pub time_s: f64,
    /// `robot_base` or `world`.
    pub frame: String,
    pub center: Vec3,
    /// Yaw of the 320 mm axis, modulo pi (NaN when ambiguous).
    pub long_axis_yaw: f64,
    pub face: Face,
    /// 1..3 estimated from height, 0 if not observable.
    pub level: usize,
    /// Outward face normal.
    pub normal: Vec3,
    pub distance_m: f64,
    pub reprojection_px: f64,
    pub ambiguity_ratio: f64,
    pub corners: [[f64; 2]; 4],
}

/// Turn one ID-13 detection into at most one stone observation (defaults of the Python module:
/// `max_reprojection_px = 2.0`, `min_ambiguity_ratio = 1.5`).
pub fn stone_hypotheses(
    detection: &MarkerDetection,
    calibration: &CameraCalibration,
    camera_id: &str,
    time_s: f64,
    max_reprojection_px: f64,
    min_ambiguity_ratio: f64,
    mut stats: Option<&mut VisionStats>,
) -> Result<Option<StoneObservation>> {
    let rt = parent_from_optical(calibration)?;
    let cam_origin = rt.1;
    struct Consistent {
        err: f64,
        face: Face,
        rp: Mat3,
        tp: Vec3,
        normal: Vec3,
    }
    let mut consistent = Vec::new();
    for c in &detection.candidates {
        let (rp, tp) = transform(&rt, &c.r, c.t);
        let mut normal = column(&rp, 2);
        if dot(normal, sub(cam_origin, tp)) < 0.0 {
            normal = scale(normal, -1.0);
        }
        let face = if normal[2].abs() < 0.35 {
            Face::Side
        } else if normal[2] > 0.85 {
            Face::Top
        } else {
            continue;
        };
        consistent.push(Consistent { err: c.reprojection_px, face, rp, tp, normal });
    }
    let observation = |center: Vec3, yaw: f64, face: Face, level: usize, normal: Vec3, distance: f64, err: f64, ratio: f64| StoneObservation {
        camera_id: camera_id.to_string(),
        time_s,
        frame: calibration.parent_frame.clone(),
        center,
        long_axis_yaw: yaw,
        face,
        level,
        normal,
        distance_m: distance,
        reprojection_px: err,
        ambiguity_ratio: ratio,
        corners: detection.corners,
    };
    if consistent.is_empty() {
        if let Some(s) = stats.as_deref_mut() {
            s.rejected_geometry += 1;
        }
        return Ok(None);
    }
    let errs: Vec<f64> = detection.candidates.iter().map(|c| c.reprojection_px).collect();
    let ratio = if errs.len() > 1 { errs[1] / errs[0].max(1e-6) } else { f64::INFINITY };
    let best = &consistent[0];
    if consistent.len() > 1 && ratio < min_ambiguity_ratio && consistent[1].face == best.face {
        let alt = &consistent[1];
        if dot(best.normal, alt.normal).clamp(-1.0, 1.0).acos().to_degrees() > 8.0 {
            // Two plausible orientations the image cannot separate: keep a presence-only observation.
            if let Some(s) = stats.as_deref_mut() {
                s.ambiguous += 1;
            }
            let tp = scale(add(best.tp, alt.tp), 0.5);
            let n = add(best.normal, alt.normal);
            let n = scale(n, 1.0 / norm(n).max(1e-9));
            let center = sub(tp, scale(n, STONE_FACE_OFFSET_M));
            let level = nearest_level(center[2]).0;
            let distance = norm(detection.candidates[0].t);
            return Ok(Some(observation(center, f64::NAN, Face::Ambiguous, level, n, distance, best.err, ratio)));
        }
    }
    if best.err > max_reprojection_px {
        if let Some(s) = stats.as_deref_mut() {
            s.rejected_geometry += 1;
        }
        return Ok(None);
    }
    let center = sub(best.tp, scale(best.normal, STONE_FACE_OFFSET_M));
    let (mut yaw, level) = match best.face {
        Face::Side => {
            // Long axis is horizontal and perpendicular to the face normal.
            let (level, gap) = nearest_level(center[2]);
            (best.normal[1].atan2(best.normal[0]) + PI / 2.0, if gap < 0.03 { level } else { 0 })
        }
        _ => {
            // The printed tag's x axis runs along the stone's long axis.
            let axis = column(&best.rp, 0);
            (axis[1].atan2(axis[0]), nearest_level(center[2]).0)
        }
    };
    yaw = (2.0 * yaw).sin().atan2((2.0 * yaw).cos()) / 2.0; // modulo pi
    if let Some(s) = stats {
        s.accepted += 1;
    }
    let distance = norm(sub(best.tp, cam_origin));
    Ok(Some(observation(center, yaw, best.face, level, best.normal, distance, best.err, ratio)))
}

/// Observations grouped by horizontal position (a quarry stack or a single stone).
#[derive(Debug, Clone, PartialEq)]
pub struct StoneColumn {
    pub center_xy: [f64; 2],
    pub observations: Vec<StoneObservation>,
}

impl StoneColumn {
    pub fn top_level(&self) -> usize {
        self.observations.iter().map(|o| o.level).max().unwrap_or(0)
    }

    /// Observations of the highest level seen (any face, including presence-only).
    pub fn top(&self) -> Vec<&StoneObservation> {
        let level = self.top_level();
        self.observations.iter().filter(|o| o.level == level).collect()
    }
}

/// Associate repeated-ID observations by geometry, never by identity (Python default radius 0.07 m).
pub fn group_columns(observations: &[StoneObservation], radius: f64) -> Vec<StoneColumn> {
    let mut columns: Vec<StoneColumn> = Vec::new();
    for o in observations {
        let xy = [o.center[0], o.center[1]];
        let found = columns.iter_mut().find(|c| ((c.center_xy[0] - xy[0]).powi(2) + (c.center_xy[1] - xy[1]).powi(2)).sqrt() < radius);
        match found {
            Some(column) => {
                column.observations.push(o.clone());
                let n = column.observations.len() as f64;
                column.center_xy = [
                    column.observations.iter().map(|q| q.center[0]).sum::<f64>() / n,
                    column.observations.iter().map(|q| q.center[1]).sum::<f64>() / n,
                ];
            }
            None => columns.push(StoneColumn { center_xy: xy, observations: vec![o.clone()] }),
        }
    }
    columns
}

#[derive(Debug, Clone, PartialEq)]
pub struct StoneEstimate {
    pub center: Vec3,
    pub long_axis_yaw: f64,
    pub normal: Vec3,
    pub count: usize,
    pub spread_m: f64,
    pub level: usize,
}

/// Median position/orientation of the side-face observations of one stone.
pub fn robust_stone_estimate(observations: &[StoneObservation]) -> Option<StoneEstimate> {
    let side: Vec<&StoneObservation> = observations.iter().filter(|o| o.face == Face::Side).collect();
    if side.is_empty() {
        return None;
    }
    let med = |f: &dyn Fn(&StoneObservation) -> f64| median(&mut side.iter().map(|o| f(o)).collect::<Vec<_>>());
    let c = [med(&|o| o.center[0]), med(&|o| o.center[1]), med(&|o| o.center[2])];
    let yaw = med(&|o| (2.0 * o.long_axis_yaw).sin()).atan2(med(&|o| (2.0 * o.long_axis_yaw).cos())) / 2.0;
    let n = [med(&|o| o.normal[0]), med(&|o| o.normal[1]), med(&|o| o.normal[2])];
    let spread = if side.len() > 1 { side.iter().map(|o| norm(sub(o.center, c))).fold(0.0, f64::max) } else { 0.0 };
    // numpy: int(np.median(levels)) truncates the median.
    let level = med(&|o| o.level as f64) as usize;
    Some(StoneEstimate { center: c, long_axis_yaw: yaw, normal: scale(n, 1.0 / norm(n).max(1e-9)), count: side.len(), spread_m: spread, level })
}

// -- beacon localizer ---------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeaconEstimate {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
    pub sigma_xy: f64,
    pub sigma_yaw: f64,
    pub side_px: f64,
    pub reprojection_px: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct BeaconRejections {
    pub frame_or_id: u64,
    pub too_small: u64,
    pub orientation_or_reprojection: u64,
}

/// Absolute robot pose from a world-mounted camera seeing our identification plate.
///
/// The plate is horizontal; the printed tag's +Y axis points along robot +X. An estimate is
/// accepted only when the tag is large enough and the PnP solution unambiguous.
#[derive(Debug, Clone)]
pub struct BeaconLocalizer {
    pub tag_id: i32,
    pub min_side_px: f64,
    pub max_reprojection_px: f64,
    pub attempts: u64,
    pub accepted: u64,
    pub rejected: BeaconRejections,
}

impl BeaconLocalizer {
    /// Python defaults: `min_side_px = 18`, `max_reprojection_px = 1.5`.
    pub fn new(tag_id: i32) -> Self {
        Self { tag_id, min_side_px: 18.0, max_reprojection_px: 1.5, attempts: 0, accepted: 0, rejected: BeaconRejections::default() }
    }

    pub fn estimate(&mut self, detection: &MarkerDetection, calibration: &CameraCalibration) -> Result<Option<BeaconEstimate>> {
        if detection.marker_id != self.tag_id || calibration.parent_frame != "world" {
            self.rejected.frame_or_id += 1;
            return Ok(None);
        }
        self.attempts += 1;
        let c = &detection.corners;
        let side = (0..4).map(|i| ((c[(i + 1) % 4][0] - c[i][0]).powi(2) + (c[(i + 1) % 4][1] - c[i][1]).powi(2)).sqrt()).sum::<f64>() / 4.0;
        if side < self.min_side_px {
            self.rejected.too_small += 1;
            return Ok(None);
        }
        let rt = parent_from_optical(calibration)?;
        let mut best: Option<(Mat3, Vec3, f64)> = None;
        for cand in &detection.candidates {
            let (rw, tw) = transform(&rt, &cand.r, cand.t);
            if rw[2][2] < 0.95 {
                continue; // tag normal must point up
            }
            if best.as_ref().is_none_or(|b| cand.reprojection_px < b.2) {
                best = Some((rw, tw, cand.reprojection_px));
            }
        }
        let Some((rw, tw, err)) = best.filter(|b| b.2 <= self.max_reprojection_px) else {
            self.rejected.orientation_or_reprojection += 1;
            return Ok(None);
        };
        let forward = column(&rw, 1);
        // Uncertainty grows with distance / pixel size (heuristic of the Python module).
        let dist = norm(sub(tw, rt.1));
        self.accepted += 1;
        Ok(Some(BeaconEstimate {
            x: tw[0],
            y: tw[1],
            z: tw[2],
            yaw: forward[1].atan2(forward[0]),
            sigma_xy: 0.004 + 0.4 * dist / side.max(1.0) * 0.02,
            sigma_yaw: 0.02 + 2.0 / side,
            side_px: side,
            reprojection_px: err,
        }))
    }
}

/// True when the central part of the image has almost no texture (something close to the lens).
/// Python default threshold: 6.0 grey levels of standard deviation.
pub fn view_obstructed(gray: &Mat, threshold_std: f64) -> Result<bool> {
    let (h, w) = (gray.rows(), gray.cols());
    let (y0, y1) = ((h as f64 * 0.3) as i32, (h as f64 * 0.9) as i32);
    let (x0, x1) = ((w as f64 * 0.3) as i32, (w as f64 * 0.7) as i32);
    let roi = Mat::roi(gray, Rect::new(x0, y0, x1 - x0, y1 - y0))?;
    let mut mean = Scalar::default();
    let mut std = Scalar::default();
    core::mean_std_dev(&roi, &mut mean, &mut std, &core::no_array())?;
    Ok(std[0] < threshold_std)
}

//! Run the Rust vision pipeline on a folder of JPEGs and print JSON in the format of the Python
//! reference script (`tests/vision_reference.py`), to compare both implementations image by image.
//!
//!     cargo run --release --features vision --example vision_compare -- <images_dir> > rust.json
//!
//! `<images_dir>` holds `calibrations.json` and `<camera>_<sequence>.jpg` files.

use std::collections::{BTreeMap, HashMap};

use match_sdk::vision::{self, BeaconLocalizer, MarkerDetector};
use match_sdk::CameraCalibration;
use serde_json::{json, Value};

fn finite(x: f64) -> Value {
    if x.is_finite() {
        json!(x)
    } else {
        Value::Null
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let dir = std::path::PathBuf::from(std::env::args().nth(1).ok_or("usage: vision_compare <images_dir>")?);
    let calibrations: BTreeMap<String, CameraCalibration> = serde_json::from_str(&std::fs::read_to_string(dir.join("calibrations.json"))?)?;
    let sizes = HashMap::from([(13, vision::STONE_MARKER_SIZE_M), (6, vision::ROBOT_TAG_SIZE_M), (1, vision::ROBOT_TAG_SIZE_M)]);
    let mut detector = MarkerDetector::new()?;
    let mut beacon = BeaconLocalizer::new(6);
    let mut paths: Vec<_> = std::fs::read_dir(&dir)?.filter_map(|e| e.ok().map(|e| e.path())).filter(|p| p.extension().is_some_and(|x| x == "jpg")).collect();
    paths.sort();
    let mut out = Vec::new();
    for path in paths {
        let name = path.file_name().unwrap().to_string_lossy().to_string();
        let camera = name.split('_').next().unwrap().to_string();
        let calibration = &calibrations[&camera];
        let gray = detector.decode(&std::fs::read(&path)?)?;
        let mut rows = Vec::new();
        for d in detector.detect(&gray, calibration, &sizes)? {
            let mut row = json!({
                "id": d.marker_id,
                "corners": d.corners,
                "candidates": d.candidates.iter().map(|c| json!({"R": c.r, "t": c.t, "err": finite(c.reprojection_px)})).collect::<Vec<_>>(),
            });
            if d.marker_id == 13 {
                row["stone"] = match vision::stone_hypotheses(&d, calibration, &camera, 0.0, 2.0, 1.5, None)? {
                    None => Value::Null,
                    Some(o) => json!({
                        "center": o.center, "yaw": finite(o.long_axis_yaw), "face": o.face.as_str(), "level": o.level,
                        "normal": o.normal, "distance_m": o.distance_m, "reprojection_px": o.reprojection_px,
                        "ambiguity_ratio": finite(o.ambiguity_ratio),
                    }),
                };
            }
            if d.marker_id == 6 {
                row["beacon"] = match beacon.estimate(&d, calibration)? {
                    None => Value::Null,
                    Some(b) => json!({"x": b.x, "y": b.y, "z": b.z, "yaw": b.yaw, "sigma_xy": b.sigma_xy,
                                      "sigma_yaw": b.sigma_yaw, "side_px": b.side_px, "reprojection_px": b.reprojection_px}),
                };
            }
            rows.push(row);
        }
        out.push(json!({"image": name, "camera": camera, "obstructed": vision::view_obstructed(&gray, 6.0)?, "detections": rows}));
    }
    println!("{}", serde_json::to_string_pretty(&out)?);
    eprintln!("{:?}", detector.stats);
    Ok(())
}

//! Cross-check of the Rust vision module against the Python `autonomy.vision` (feature `vision`).
//!
//! * `tests/fixtures/images/`: simulator JPEGs and the Python + OpenCV output on them
//!   (`tests/vision_reference.py`).
//! * `tests/fixtures/vision_logic.json`: synthetic detections covering ambiguous pairs, rejections,
//!   beacon decisions, column grouping and robust estimates (`tests/vision_logic_reference.py`).
#![cfg(feature = "vision")]

use std::collections::{BTreeMap, HashMap};

use match_sdk::vision::{self, BeaconLocalizer, MarkerDetection, MarkerDetector, PoseCandidate, VisionStats};
use match_sdk::CameraCalibration;
use serde_json::Value;

fn fixtures() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures")
}

fn f(v: &Value) -> f64 {
    v.as_f64().unwrap_or(f64::NAN)
}

fn v3(v: &Value) -> [f64; 3] {
    [f(&v[0]), f(&v[1]), f(&v[2])]
}

/// `b` comes from JSON, where NaN and infinities are written `null` (read back as NaN).
fn close(a: f64, b: f64, tol: f64) -> bool {
    (!a.is_finite() && b.is_nan()) || (a - b).abs() <= tol
}

fn close3(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    (0..3).all(|i| close(a[i], b[i], tol))
}

fn candidates(case: &Value) -> Vec<PoseCandidate> {
    case["candidates"]
        .as_array()
        .unwrap()
        .iter()
        .map(|c| {
            let r = c["R"].as_array().unwrap();
            PoseCandidate { r: [v3(&r[0]), v3(&r[1]), v3(&r[2])], t: v3(&c["t"]), reprojection_px: f(&c["err"]) }
        })
        .collect()
}

fn detection(case: &Value) -> MarkerDetection {
    let c = case["corners"].as_array().unwrap();
    let mut corners = [[0.0; 2]; 4];
    for (i, p) in c.iter().enumerate() {
        corners[i] = [f(&p[0]), f(&p[1])];
    }
    MarkerDetection { marker_id: case["marker_id"].as_i64().unwrap() as i32, corners, candidates: candidates(case) }
}

#[test]
fn images_match_python_opencv() {
    let dir = fixtures().join("images");
    let calibrations: BTreeMap<String, CameraCalibration> =
        serde_json::from_str(&std::fs::read_to_string(dir.join("calibrations.json")).unwrap()).unwrap();
    let reference: Vec<Value> = serde_json::from_str(&std::fs::read_to_string(dir.join("reference.json")).unwrap()).unwrap();
    let sizes = HashMap::from([(13, vision::STONE_MARKER_SIZE_M), (6, vision::ROBOT_TAG_SIZE_M), (1, vision::ROBOT_TAG_SIZE_M)]);
    let mut detector = MarkerDetector::new().unwrap();
    let mut checked = 0;
    for image in &reference {
        let camera = image["camera"].as_str().unwrap();
        let calibration = &calibrations[camera];
        let gray = detector.decode(&std::fs::read(dir.join(image["image"].as_str().unwrap())).unwrap()).unwrap();
        assert_eq!(vision::view_obstructed(&gray, 6.0).unwrap(), image["obstructed"].as_bool().unwrap());
        let mut found = detector.detect(&gray, calibration, &sizes).unwrap();
        let expected = image["detections"].as_array().unwrap();
        assert_eq!(found.len(), expected.len(), "{}", image["image"]);
        for e in expected {
            let ec = &e["corners"];
            let index = found
                .iter()
                .position(|d| d.marker_id as i64 == e["id"].as_i64().unwrap() && (0..4).all(|i| close(d.corners[i][0], f(&ec[i][0]), 1e-3) && close(d.corners[i][1], f(&ec[i][1]), 1e-3)))
                .unwrap_or_else(|| panic!("{}: marker {} not found at the same corners", image["image"], e["id"]));
            let d = found.remove(index);
            for (c, k) in d.candidates.iter().zip(candidates(e)) {
                assert!(close3(c.t, k.t, 1e-6) && close(c.reprojection_px, k.reprojection_px, 1e-5));
            }
            if d.marker_id == 13 {
                let stone = vision::stone_hypotheses(&d, calibration, camera, 0.0, 2.0, 1.5, None).unwrap();
                match (&stone, e["stone"].is_null()) {
                    (None, true) => {}
                    (Some(s), false) => {
                        assert_eq!(s.face.as_str(), e["stone"]["face"]);
                        assert_eq!(s.level as i64, e["stone"]["level"].as_i64().unwrap());
                        assert!(close3(s.center, v3(&e["stone"]["center"]), 1e-6));
                    }
                    _ => panic!("{}: stone decision differs", image["image"]),
                }
            }
            checked += 1;
        }
    }
    assert!(checked >= 10, "fixture should exercise detections ({checked})");
}

#[test]
fn stone_and_beacon_logic_matches_python() {
    let data: Value = serde_json::from_str(&std::fs::read_to_string(fixtures().join("vision_logic.json")).unwrap()).unwrap();
    let calibrations: BTreeMap<String, CameraCalibration> =
        serde_json::from_value(serde_json::from_str::<Value>(&std::fs::read_to_string(fixtures().join("calibrations.json")).unwrap()).unwrap()["calibrations"].clone()).unwrap();
    let mut stones = Vec::new();
    let mut faces: BTreeMap<String, usize> = BTreeMap::new();
    for (i, case) in data["cases"].as_array().unwrap().iter().enumerate() {
        let camera = case["camera"].as_str().unwrap();
        let calibration = &calibrations[camera];
        let det = detection(case);
        let expected = &case["expected"];
        if case["kind"] == "stone" {
            let mut stats = VisionStats::default();
            let got = vision::stone_hypotheses(&det, calibration, camera, 1.5, 2.0, 1.5, Some(&mut stats)).unwrap();
            let s = &case["stats"];
            assert_eq!(
                (stats.accepted, stats.ambiguous, stats.rejected_geometry),
                (s["accepted"].as_u64().unwrap(), s["ambiguous"].as_u64().unwrap(), s["rejected_geometry"].as_u64().unwrap()),
                "case {i}: stats"
            );
            match got {
                None => {
                    assert!(expected.is_null(), "case {i}: rejected in Rust only");
                    *faces.entry("rejected".into()).or_default() += 1;
                }
                Some(o) => {
                    assert!(!expected.is_null(), "case {i}: accepted in Rust only");
                    assert_eq!(o.face.as_str(), expected["face"], "case {i}");
                    assert_eq!(o.level as i64, expected["level"].as_i64().unwrap(), "case {i}");
                    assert!(close3(o.center, v3(&expected["center"]), 1e-9), "case {i}: center");
                    assert!(close3(o.normal, v3(&expected["normal"]), 1e-9), "case {i}: normal");
                    assert!(close(o.long_axis_yaw, f(&expected["yaw"]), 1e-9), "case {i}: yaw");
                    assert!(close(o.distance_m, f(&expected["distance_m"]), 1e-9), "case {i}: distance");
                    assert!(close(o.ambiguity_ratio, f(&expected["ambiguity_ratio"]), 1e-9), "case {i}: ratio");
                    *faces.entry(o.face.as_str().into()).or_default() += 1;
                    stones.push(o);
                }
            }
        } else {
            let mut localizer = BeaconLocalizer::new(6);
            let got = localizer.estimate(&det, calibration).unwrap();
            let r = &case["rejected"];
            assert_eq!(
                (localizer.rejected.frame_or_id, localizer.rejected.too_small, localizer.rejected.orientation_or_reprojection),
                (r["frame_or_id"].as_u64().unwrap(), r["too_small"].as_u64().unwrap(), r["orientation_or_reprojection"].as_u64().unwrap()),
                "case {i}: beacon rejection"
            );
            match got {
                None => assert!(expected.is_null(), "case {i}: beacon accepted in Python only"),
                Some(b) => {
                    for (key, value) in [("x", b.x), ("y", b.y), ("z", b.z), ("yaw", b.yaw), ("sigma_xy", b.sigma_xy), ("sigma_yaw", b.sigma_yaw), ("side_px", b.side_px)] {
                        assert!(close(value, f(&expected[key]), 1e-9), "case {i}: beacon {key}");
                    }
                }
            }
        }
    }
    for face in ["side", "top", "ambiguous", "rejected"] {
        assert!(faces.get(face).copied().unwrap_or(0) > 5, "fixture should exercise {face}: {faces:?}");
    }
    let columns = vision::group_columns(&stones, 0.07);
    let expected = data["columns"].as_array().unwrap();
    assert_eq!(columns.len(), expected.len());
    for (c, e) in columns.iter().zip(expected) {
        assert!(close(c.center_xy[0], f(&e["center_xy"][0]), 1e-9) && close(c.center_xy[1], f(&e["center_xy"][1]), 1e-9));
        assert_eq!(c.observations.len() as i64, e["count"].as_i64().unwrap());
        assert_eq!(c.top_level() as i64, e["top_level"].as_i64().unwrap());
        match (vision::robust_stone_estimate(&c.observations), e["estimate"].is_null()) {
            (None, true) => {}
            (Some(s), false) => {
                let x = &e["estimate"];
                assert!(close3(s.center, v3(&x["center"]), 1e-9) && close3(s.normal, v3(&x["normal"]), 1e-9));
                assert!(close(s.long_axis_yaw, f(&x["yaw"]), 1e-9) && close(s.spread_m, f(&x["spread_m"]), 1e-9));
                assert_eq!((s.count as i64, s.level as i64), (x["count"].as_i64().unwrap(), x["level"].as_i64().unwrap()));
            }
            _ => panic!("robust estimate presence differs"),
        }
    }
}

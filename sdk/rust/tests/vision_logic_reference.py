"""Synthetic detections run through autonomy.vision (Python) for the Rust cross-check.

Covers what simulator images rarely produce: ambiguous IPPE pairs, oblique faces, reprojection
rejections, beacon acceptance and rejection, column grouping and robust estimates. Writes the inputs
and the Python outputs to tests/fixtures/vision_logic.json. Run from the repository root:

    .venv/bin/python sdk/rust/tests/vision_logic_reference.py
"""
import json
import math
import pathlib
import random
import sys

sys.path.insert(0, '.')
import numpy as np
from autonomy import vision
from sensor_foundations.contracts import CameraCalibration

HERE = pathlib.Path(__file__).parent
CALIBRATIONS = json.load(open(HERE / 'fixtures' / 'calibrations.json'))['calibrations']


def calibration(name):
    v = CALIBRATIONS[name]
    return CameraCalibration(v['calibration_id'], v['width'], v['height'], tuple(map(tuple, v['intrinsic_matrix'])),
                             v['distortion_model'], tuple(v['distortion_coefficients']), v['parent_frame'],
                             tuple(map(tuple, v['parent_from_optical'])))


def rotation(axis, angle):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def frame_with_normal(normal, spin):
    """Rotation whose third column is ``normal``, spun by ``spin`` around it."""
    z = np.asarray(normal, float) / np.linalg.norm(normal)
    helper = np.array([0.0, 0.0, 1.0]) if abs(z[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x = np.cross(helper, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z]) @ rotation([0, 0, 1], spin)


def none_if_nan(x):
    return None if isinstance(x, float) and not math.isfinite(x) else x


def stone_json(o):
    if o is None:
        return None
    return {'center': o.center.tolist(), 'yaw': none_if_nan(float(o.long_axis_yaw)), 'face': o.face, 'level': o.level,
            'normal': o.normal.tolist(), 'distance_m': o.distance_m, 'reprojection_px': o.reprojection_px,
            'ambiguity_ratio': none_if_nan(float(o.ambiguity_ratio))}


def main():
    rng = random.Random(20261221)
    cases = []
    stones = []
    for i in range(240):
        camera = 'robot' if i % 2 else 'lateral'
        cal = calibration(camera)
        T = np.array(cal.parent_from_optical)
        R_po, t_po = T[:3, :3], T[:3, 3]
        kind = rng.choice(['side', 'side', 'top', 'oblique', 'down'])
        heading = rng.uniform(-math.pi, math.pi)
        normal = {'side': [math.cos(heading), math.sin(heading), 0.0], 'top': [0.0, 0.0, 1.0],
                  'oblique': [math.cos(heading), math.sin(heading), 1.0], 'down': [0.0, 0.0, -1.0]}[kind]
        if rng.random() < 0.5:
            normal = [-v for v in normal]        # exercises the flip towards the camera
        # Marker centre in the parent frame, 0.3 to 1.2 m in front of the camera, at a stone level.
        forward = R_po @ np.array([0.0, 0.0, 1.0])
        centre = t_po + forward * rng.uniform(0.3, 1.2)
        centre[2] = rng.choice(vision.LEVEL_Z) + rng.uniform(-0.04, 0.04)
        R1 = frame_with_normal(normal, rng.uniform(-math.pi, math.pi))
        R2 = R1 @ rotation([rng.uniform(-1, 1), rng.uniform(-1, 1), 0.2], math.radians(rng.uniform(1.0, 30.0)))
        err0 = rng.uniform(0.05, 3.0)
        errs = sorted([err0, err0 * rng.uniform(1.0, 3.0)])
        candidates = []
        for R, err in zip((R1, R2), errs):
            R_opt = R_po.T @ R
            t_opt = R_po.T @ (centre + rng.uniform(-0.002, 0.002) - t_po)
            candidates.append((R_opt, t_opt, err))
        if rng.random() < 0.1:
            candidates = candidates[:1]
        corners = np.array([[100.0, 100.0], [130.0, 101.0], [129.0, 131.0], [99.0, 130.0]]) + rng.uniform(0, 300)
        det = vision.MarkerDetection(13, corners, candidates)
        stats = vision.VisionStats()
        obs = vision.stone_hypotheses(det, cal, camera, 1.5, stats=stats)
        if obs is not None:
            stones.append(obs)
        cases.append({'kind': 'stone', 'camera': camera, 'marker_id': 13, 'corners': corners.tolist(),
                      'candidates': [{'R': R.tolist(), 't': t.tolist(), 'err': e} for R, t, e in candidates],
                      'expected': stone_json(obs),
                      'stats': {'accepted': stats.accepted, 'ambiguous': stats.ambiguous, 'rejected_geometry': stats.rejected_geometry}})

    lateral = calibration('lateral')
    T = np.array(lateral.parent_from_optical)
    for i in range(80):
        tag = rng.choice([6, 6, 6, 1])
        up = rng.random() < 0.7
        Rw = frame_with_normal([0, 0, 1] if up else [0.4, 0.2, 1.0], rng.uniform(-math.pi, math.pi))
        tw = np.array([rng.uniform(-1.2, 1.2), rng.uniform(-0.8, 0.8), vision.ROBOT_TAG_HEIGHT_M])
        side = rng.uniform(8.0, 40.0)
        corners = np.array([[0, 0], [side, 0], [side, side], [0, side]], float) + rng.uniform(0, 400)
        err = rng.uniform(0.1, 2.5)
        candidates = [(T[:3, :3].T @ Rw, T[:3, :3].T @ (tw - T[:3, 3]), err)]
        if rng.random() < 0.5:
            Rw2 = Rw @ rotation([1, 0, 0], math.radians(rng.uniform(5, 40)))
            candidates.append((T[:3, :3].T @ Rw2, T[:3, :3].T @ (tw - T[:3, 3]), err * rng.uniform(0.5, 2.0)))
        localizer = vision.BeaconLocalizer(tag_id=6)
        result = localizer.estimate(vision.MarkerDetection(tag, corners, candidates), lateral)
        cases.append({'kind': 'beacon', 'camera': 'lateral', 'marker_id': tag, 'corners': corners.tolist(),
                      'candidates': [{'R': R.tolist(), 't': t.tolist(), 'err': e} for R, t, e in candidates],
                      'expected': result, 'rejected': localizer.rejected})

    columns = vision.group_columns(stones)
    grouping = [{'center_xy': c.center_xy.tolist(), 'count': len(c.observations), 'top_level': c.top_level,
                 'estimate': None if (e := vision.robust_stone_estimate(c.observations)) is None else
                 {'center': e['center'].tolist(), 'yaw': e['long_axis_yaw'], 'normal': e['normal'].tolist(),
                  'count': e['count'], 'spread_m': e['spread_m'], 'level': e['level']}}
                for c in columns]
    out = {'cases': cases, 'columns': grouping}
    (HERE / 'fixtures' / 'vision_logic.json').write_text(json.dumps(out, separators=(',', ':')))
    faces = [c['expected']['face'] if c['expected'] else 'rejected' for c in cases if c['kind'] == 'stone']
    beacons = [c['expected'] is not None for c in cases if c['kind'] == 'beacon']
    print({f: faces.count(f) for f in set(faces)}, 'beacons accepted', sum(beacons), '/', len(beacons), 'columns', len(columns))


if __name__ == '__main__':
    main()

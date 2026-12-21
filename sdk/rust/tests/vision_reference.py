"""Reference outputs of autonomy.vision (Python + OpenCV) on a folder of JPEGs, for vision_compare.py.

Run from the repository root with the project venv:

    .venv/bin/python sdk/rust/tests/vision_reference.py <images_dir> python.json

<images_dir> holds calibrations.json and <camera>_<sequence>.jpg files.
"""
import json, sys, pathlib, math
sys.path.insert(0, '.')
import numpy as np
from autonomy import vision
from sensor_foundations.contracts import CameraCalibration

src = pathlib.Path(sys.argv[1])
cals = {k: CameraCalibration(**{kk: (tuple(map(tuple, vv)) if kk in ('intrinsic_matrix', 'parent_from_optical') else vv) for kk, vv in v.items()})
        for k, v in json.load(open(src / 'calibrations.json')).items()}
det = vision.MarkerDetector()
beacon = vision.BeaconLocalizer(tag_id=6)
def f(x):
    return None if x is None or (isinstance(x, float) and not math.isfinite(x)) else x
out = []
for path in sorted(src.glob('*.jpg')):
    cam = path.stem.split('_')[0]
    class F: image = path.read_bytes()
    gray = det.decode(F)
    dets = det.detect(gray, cals[cam], {13: vision.STONE_MARKER_SIZE_M, 6: vision.ROBOT_TAG_SIZE_M, 1: vision.ROBOT_TAG_SIZE_M})
    rows = []
    for d in dets:
        row = {'id': d.marker_id, 'corners': d.corners.tolist(),
               'candidates': [{'R': R.tolist(), 't': t.tolist(), 'err': f(e)} for R, t, e in d.candidates]}
        if d.marker_id == 13:
            o = vision.stone_hypotheses(d, cals[cam], cam, 0.0)
            row['stone'] = None if o is None else {'center': o.center.tolist(), 'yaw': f(o.long_axis_yaw), 'face': o.face, 'level': o.level,
                                                   'normal': o.normal.tolist(), 'distance_m': o.distance_m, 'reprojection_px': o.reprojection_px,
                                                   'ambiguity_ratio': f(o.ambiguity_ratio)}
        if d.marker_id == 6:
            row['beacon'] = beacon.estimate(d, cals[cam])
        rows.append(row)
    out.append({'image': path.name, 'camera': cam, 'obstructed': bool(vision.view_obstructed(gray)), 'detections': rows})
json.dump(out, open(sys.argv[2], 'w'), indent=1)
print(sum(len(o['detections']) for o in out), 'detections;', sum(1 for o in out for d in o['detections'] if d.get('stone')), 'stones;',
      sum(1 for o in out for d in o['detections'] if d.get('beacon')), 'beacons')

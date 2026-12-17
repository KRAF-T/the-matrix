"""Benchmark an isolated Godot 3-D marker with projected corner ground truth."""
import json
import math
from pathlib import Path
import resource
import subprocess
import tempfile
import time
import cv2
import numpy as np
from benchmark_aruco_ground_truth import PROFILES, OBJECT, detect

ROOT = Path(__file__).resolve().parents[1]
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
params = cv2.aruco.DetectorParameters() if hasattr(cv2.aruco, 'DetectorParameters') else cv2.aruco.DetectorParameters_create()
params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
samples = []
with tempfile.TemporaryDirectory() as tmp:
    for profile, (width, height) in PROFILES.items():
        for distance, angle, background in ((.8, 0, 1.0), (1.5, 35, 1.0), (.8, 0, .7)):
            path = str(Path(tmp) / 'frame')
            subprocess.run(['godot', '--path', str(ROOT), '--script', 'res://validation/render_marker_scene.gd', '--',
                            str(width), str(height), str(distance), str(angle), path, str(background)], check=True, stdout=subprocess.DEVNULL)
            truth = json.loads(Path(path + '.json').read_text())
            image = cv2.imread(path + '.png', cv2.IMREAD_GRAYSCALE)
            start = time.perf_counter()
            corners, ids, _ = detect(image, dictionary, params)
            elapsed = (time.perf_counter()-start)*1000
            ids = [] if ids is None else ids.ravel().tolist()
            selected = [c.reshape(4,2) for c, ident in zip(corners, ids) if ident == 13]
            result = {'profile': profile, 'distance_m': distance, 'angle_deg': angle, 'background': background, 'detected': bool(selected),
                      'false_detections': len(ids)-len(selected) + max(0,len(selected)-1), 'latency_ms': elapsed}
            if selected:
                observed = selected[0]
                expected = np.asarray(truth['corners'])
                result['corner_rmse_px'] = float(np.sqrt(np.mean(np.sum((observed-expected)**2, axis=1))))
                focal = height / (2*math.tan(math.radians(76)/2))
                k = np.array([[focal,0,width/2],[0,focal,height/2],[0,0,1]], dtype=np.float64)
                ok, rv, tv = cv2.solvePnP(OBJECT, observed.astype(np.float64), k, None, flags=cv2.SOLVEPNP_ITERATIVE)
                if ok:
                    r_gt = cv2.Rodrigues(np.array([math.radians(angle),0.,0.]))[0]
                    r_est = cv2.Rodrigues(rv)[0]
                    result['translation_error_m'] = float(np.linalg.norm(tv.ravel() - np.array([0,0,distance])))
                    result['rotation_error_deg'] = float(math.degrees(math.acos(np.clip((np.trace(r_est @ r_gt.T)-1)/2,-1,1))))
            samples.append(result)
            print(json.dumps(result), flush=True)
report = {'samples': samples, 'opencv': cv2.__version__, 'active_marker_m': .08,
          'peak_rss_native_units': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
          'limitations': 'Controlled isolated static 3-D marker on white or grey backgrounds; no match, occlusion, temporal effects, stack or moving objects.'}
(ROOT / 'validation/camera-current/rendered-marker-ground-truth.json').write_text(json.dumps(report,indent=2)+'\n')

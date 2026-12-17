"""Controlled projected-marker benchmark; not the physical-match scene.

Uses one known ID 13 marker per image, so it never treats repeated IDs as identities.
"""
import argparse
import json
import math
from pathlib import Path
import resource
import time
import cv2
import numpy as np

PROFILES = {'legacy': (640, 360), 'development': (640, 480),
            'intermediate': (1920, 1440), 'hawkeye_reference': (4624, 3472)}
LENGTH_M = .08  # active black square; existing 100 mm label includes quiet zone
OBJECT = np.array([[-.04, -.04, 0], [.04, -.04, 0], [.04, .04, 0], [-.04, .04, 0]], dtype=np.float64)


def detect(image, dictionary, params):
    if hasattr(cv2.aruco, 'ArucoDetector'):
        return cv2.aruco.ArucoDetector(dictionary, params).detectMarkers(image)
    return cv2.aruco.detectMarkers(image, dictionary, parameters=params)


def run(width, height, distance, angle, level, brightness, occlusion, speed_px, readout_s, exposure_s, rng):
    focal = height / (2 * math.tan(math.radians(76) / 2))
    camera = np.array([[focal, 0, width/2], [0, focal, height/2], [0, 0, 1]], dtype=np.float64)
    rotation = np.array([math.radians(angle), 0., 0.])
    position = np.array([0., (level-2)*.08, distance])
    corners = cv2.projectPoints(OBJECT, rotation, position, camera, None)[0].reshape(4, 2)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    params = cv2.aruco.DetectorParameters() if hasattr(cv2.aruco, 'DetectorParameters') else cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    marker = (cv2.aruco.generateImageMarker(dictionary, 13, 600) if hasattr(cv2.aruco, 'generateImageMarker')
              else cv2.aruco.drawMarker(dictionary, 13, 600))
    tile = np.full((800, 800), 255, np.uint8)
    tile[100:700, 100:700] = marker
    source = np.float32([[100,100], [699,100], [699,699], [100,699]])
    transform = cv2.getPerspectiveTransform(source, corners.astype(np.float32))
    image = cv2.warpPerspective(tile, transform, (width, height), flags=cv2.INTER_LINEAR, borderValue=200)
    if speed_px:
        # Two actual, translated image samples are blended; this is a controlled
        # 2-D motion surrogate, not a physical match simulation.
        shifted = cv2.warpAffine(image, np.float32([[1, 0, speed_px], [0, 1, 0]]), (width,height), borderValue=200)
        # Blend two projected positions with the same row-weight approximation
        # as the simulator, for a 40 ms interval between source samples.
        for row in range(height):
            lag = min(1.0, (readout_s * (1.0 - (row + .5) / height) + exposure_s * .5) / .04)
            image[row] = cv2.addWeighted(image[row], 1.0 - lag, shifted[row], lag, 0).reshape(-1)
    if occlusion:
        lo, hi = corners.min(axis=0).astype(int), corners.max(axis=0).astype(int)
        cv2.rectangle(image, (int(lo[0]), int(lo[1])), (int(lo[0] + (hi[0]-lo[0])*occlusion), int(hi[1])), 128, -1)
    if brightness != 1.0:
        image = np.clip(image.astype(np.float32) * brightness + rng.normal(0, 3, image.shape), 0, 255).astype(np.uint8)
    started = time.perf_counter()
    detected, ids, _ = detect(image, dictionary, params)
    elapsed_ms = 1000*(time.perf_counter()-started)
    ids = [] if ids is None else ids.ravel().tolist()
    selected = [c.reshape(4,2) for c, ident in zip(detected, ids) if ident == 13]
    result = {'detected': bool(selected), 'false_detections': len(ids)-len(selected) + max(0, len(selected)-1),
              'latency_ms': elapsed_ms, 'projected_side_px': float(np.linalg.norm(corners[1]-corners[0]))}
    if selected:
        observed = min(selected, key=lambda x: float(np.linalg.norm(x-corners)))
        result['corner_rmse_px'] = float(np.sqrt(np.mean(np.sum((observed-corners)**2, axis=1))))
        ok, rvec, tvec = cv2.solvePnP(OBJECT, observed.astype(np.float64), camera, None, flags=cv2.SOLVEPNP_ITERATIVE)
        if ok:
            r_est = cv2.Rodrigues(rvec)[0]; r_gt = cv2.Rodrigues(rotation)[0]
            result['translation_error_m'] = float(np.linalg.norm(tvec.ravel()-position))
            result['rotation_error_deg'] = float(math.degrees(math.acos(np.clip((np.trace(r_est @ r_gt.T)-1)/2, -1, 1))))
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, default=Path(__file__).parent / 'camera-profiles/aruco-ground-truth.json')
    args = parser.parse_args()
    rng = np.random.default_rng(42)
    scenarios = [(0.8, 0, 1., 0., 0, 0., 0.), (1.5, 45, 1., 0., 3, .02, .012), (2., 25, .4, .15, 0, 0., 0.)]
    samples = []
    for profile, (w,h) in PROFILES.items():
        for distance, angle, light, occlusion, motion, readout, exposure in scenarios:
            for level in (1, 2, 3):
                result = run(w, h, distance, angle, level, light, occlusion, motion, readout, exposure, rng)
                result.update(profile=profile, distance_m=distance, angle_deg=angle, stack_level=level,
                              brightness=light, occlusion_fraction=occlusion, motion_px=motion, readout_s=readout, exposure_s=exposure)
                samples.append(result)
    summary = {}
    for name in PROFILES:
        group = [s for s in samples if s['profile'] == name]
        summary[name] = {'recall': sum(s['detected'] for s in group)/len(group),
                         'false_detections': sum(s['false_detections'] for s in group),
                         'mean_latency_ms': sum(s['latency_ms'] for s in group)/len(group)}
    report = {'seed': 42, 'opencv': cv2.__version__, 'active_marker_m': LENGTH_M, 'samples': samples, 'summary': summary,
              'peak_rss_native_units': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
              'limitations': 'One projected marker per synthetic frame; controlled two-frame 2-D rolling/exposure surrogate; errors are relative to the unshifted instantaneous geometry, not physical scene motion or a match-level benchmark.'}
    args.output.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(summary, indent=2))

if __name__ == '__main__':
    main()

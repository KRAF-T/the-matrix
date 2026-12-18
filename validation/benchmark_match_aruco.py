"""Opt-in physical-match camera benchmark, using acquisition-keyed evaluation truth.

Truth is obtained only through the separate evaluation command, never camera frames.
"""
import argparse
from contextlib import closing
import json
import math
from pathlib import Path
import resource
import subprocess
import sys
import tempfile
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from camera_stream import frames
from sensor_foundations.simulation import SimulationConnection
from benchmark_camera_profiles import unused_port
from benchmark_aruco_ground_truth import OBJECT, detect

PROFILES = ('legacy', 'development', 'intermediate', 'hawkeye_reference')
SCENARIOS = {
    'central_stationary': ('central', False, False, False, False),
    'central_degraded': ('central', False, False, False, True),
    'central_occluded': ('central', True, False, False, False),
    'central_moving_ideal': ('central', False, True, False, False),
    'central_moving_temporal': ('central', False, True, True, False),
    'robot_moving_ideal': ('robot', False, True, False, False),
    'robot_moving_temporal': ('robot', False, True, True, False),
}


def evaluate(image, truth, calibration, dictionary, params):
    start = time.perf_counter()
    detections, ids, _ = detect(image, dictionary, params)
    latency_ms = (time.perf_counter() - start) * 1000
    ids = [] if ids is None else ids.ravel().tolist()
    found = [c.reshape(4, 2) for c, ident in zip(detections, ids) if ident == 13]
    k = np.asarray(calibration.intrinsic_matrix, dtype=np.float64)
    dist = np.asarray(calibration.distortion_coefficients, dtype=np.float64) if calibration.distortion_coefficients else None
    candidates = []
    for marker in truth['markers']:
        coords = np.asarray(marker['corners_optical_m'], dtype=np.float64)
        if np.any(coords[:, 2] <= .01):
            continue
        points = cv2.projectPoints(coords, np.zeros(3), np.zeros(3), k, dist)[0].reshape(4, 2)
        in_bounds = np.all((points[:, 0] >= 0) & (points[:, 0] < image.shape[1]) &
                           (points[:, 1] >= 0) & (points[:, 1] < image.shape[0]))
        if not in_bounds:
            continue
        visible = sum(marker['visible_corners'])
        candidates.append({'points': points, 'visible': visible, 'marker': marker})
    # Geometric assignment uses four ordered corners and one-to-one pairing;
    # repeated ID 13 is never interpreted as an identity.
    possibilities = []
    for i, observed in enumerate(found):
        for j, candidate in enumerate(candidates):
            error = float(np.sqrt(np.mean(np.sum((observed - candidate['points']) ** 2, axis=1))))
            side = float(np.linalg.norm(candidate['points'][1] - candidate['points'][0]))
            if error <= max(4.0, side * .4):
                possibilities.append((error, i, j))
    matches, used_i, used_j = [], set(), set()
    for error, i, j in sorted(possibilities):
        if i not in used_i and j not in used_j:
            used_i.add(i); used_j.add(j); matches.append((error, i, j))
    errors, translation, rotation = [], [], []
    target_pose = {}
    full_matched = 0
    for error, i, j in matches:
        candidate = candidates[j]
        if candidate['visible'] != 4:
            continue
        full_matched += 1
        errors.append(error)
        ok, rv, tv = cv2.solvePnP(OBJECT, found[i].astype(np.float64), k, dist, flags=cv2.SOLVEPNP_ITERATIVE)
        if ok:
            marker = candidate['marker']
            translation_error = float(np.linalg.norm(tv.ravel() - np.asarray(marker['position_optical_m'])))
            translation.append(translation_error)
            expected = np.asarray(marker['rotation_optical'])
            estimated = cv2.Rodrigues(rv)[0]
            rotation_error = float(math.degrees(math.acos(np.clip((np.trace(estimated @ expected.T)-1)/2, -1, 1))))
            rotation.append(rotation_error)
            target_pose[j] = {'translation_error_m': translation_error, 'rotation_error_deg': rotation_error}
    target_errors = {j: error for error, _, j in matches}
    targets = []
    for j, candidate in enumerate(candidates):
        marker = candidate['marker']
        position = np.asarray(marker['position_optical_m'])
        normal = np.asarray(marker['rotation_optical'])[:, 2]
        angle = math.degrees(math.acos(np.clip(abs(float(np.dot(normal, position))) / np.linalg.norm(position), 0, 1)))
        targets.append({'level': marker['level'], 'distance_m': float(np.linalg.norm(position)),
                        'viewing_angle_deg': angle, 'stone_speed_mps': marker['stone_speed_mps'], 'visible_corners': candidate['visible'],
                        'matched': j in used_j, 'corner_rmse_px': target_errors.get(j),
                        'pose_error': target_pose.get(j)})
    return {'eligible': sum(c['visible'] == 4 for c in candidates), 'detected_eligible': full_matched,
            'targets': targets,
            'partially_occluded': sum(0 < c['visible'] < 4 for c in candidates),
            'partially_occluded_matched': sum(0 < candidates[j]['visible'] < 4 for _, _, j in matches),
            'fully_occluded': sum(c['visible'] == 0 for c in candidates),
            'id13_detections': len(found), 'unmatched_id13_detections': len(found)-len(used_i),
            'other_id_detections': len(ids)-len(found), 'corner_rmse_px': errors,
            'translation_error_m': translation, 'rotation_error_deg': rotation, 'latency_ms': latency_ms}


def run(profile, scenario, count):
    camera, occlusion, moving, temporal, degraded = SCENARIOS[scenario]
    config = json.loads((ROOT / 'sensor_config.json').read_text())
    for name in config['simulation']['cameras']:
        config['simulation']['cameras'][name] = {'enabled': name == camera, 'profile': profile}
    if temporal:
        config['simulation']['cameras'][camera]['effects'] = {'enabled': True, 'readout_s': .02, 'exposure_s': .012}
    if degraded:
        config['simulation']['cameras'][camera]['effects'] = {
            'enabled': True, 'exposure_gain': .55, 'noise_std': .025, 'focus_radius_px': 1.0}
        config['simulation']['cameras'][camera]['jpeg_quality'] = .6
    stream_port, command_port = unused_port(), unused_port()
    while stream_port == command_port:
        command_port = unused_port()
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / 'config.json'
        path.write_text(json.dumps(config))
        command = ['godot', '--path', str(ROOT), '--', '--sensor-foundations', '--clean', '--evaluation',
                   '--camera-evaluation', f'--sensor-config={path}', f'--stream-port={stream_port}',
                   f'--command-port={command_port}']
        if occlusion:
            command.append(f'--camera-benchmark-occlusion={camera}')
        if moving:
            command.append('--camera-benchmark-robot-pose=-0.465,-0.05,0')
        with open(Path(tmp) / 'godot.log', 'w+') as log:
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 30
                while True:
                    try:
                        conn = SimulationConnection(port=command_port, timeout=30)
                        break
                    except OSError:
                        if process.poll() is not None or time.monotonic() > deadline:
                            log.flush(); log.seek(0)
                            raise RuntimeError(f'Godot failed: {log.read()}')
                        time.sleep(.1)
                with conn:
                    session, calibrations = conn.calibrations()
                    cal = calibrations[camera]
                    conn.start()
                    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
                    params = cv2.aruco.DetectorParameters() if hasattr(cv2.aruco, 'DetectorParameters') else cv2.aruco.DetectorParameters_create()
                    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
                    records, snapshots = [], {}
                    drops = 0
                    start_wall = time.monotonic()
                    with closing(frames(stream_port, timeout=60)) as stream:
                        attempts = 0
                        while len(records) < count and attempts < count * 5 + 10:
                            if moving:
                                conn.request('drive', forward=.8, right=0., turn=0.)
                            frame = next(stream)
                            received_wall = time.monotonic()
                            attempts += 1
                            response = conn.request('camera_truth')
                            drops = response['camera_truth_drops']
                            for snap in response['camera_truth']:
                                snapshots[(snap['camera_id'], snap['sequence'])] = snap
                            seq = frame.camera_sequences[camera]
                            truth = snapshots.get((camera, seq))
                            if truth is None or attempts <= 2:
                                continue
                            if truth['session_id'] != session or abs(truth['time_s'] - frame.time_s) > 1e-6:
                                raise RuntimeError('Camera image and truth do not share acquisition identity')
                            data = cv2.imdecode(np.frombuffer(frame.jpeg[camera], np.uint8), cv2.IMREAD_GRAYSCALE)
                            measurement = evaluate(data, truth, cal, dictionary, params)
                            previous_truth = snapshots.get((camera, seq - 1))
                            if previous_truth is not None:
                                previous = evaluate(data, previous_truth, cal, dictionary, params)
                                measurement['previous_truth_corner_rmse_px'] = previous['corner_rmse_px']
                                measurement['previous_truth_translation_error_m'] = previous['translation_error_m']
                            measurement.update(sequence=seq, simulation_time_s=frame.time_s,
                                               wall_received_s=received_wall - start_wall,
                                               robot_speed_mps=truth['robot_speed_mps'])
                            records.append(measurement)
                    wall = time.monotonic() - start_wall
                    rss = int(subprocess.check_output(['ps','-o','rss=','-p',str(process.pid)], text=True).strip())
                    if len(records) != count:
                        raise RuntimeError(f'Only {len(records)} images had matching truth')
                    return {'profile': profile, 'scenario': scenario, 'camera': camera, 'frames': records,
                            'wall_s': wall, 'truth_queue_drops': drops, 'godot_rss_kib_at_end': rss}
            finally:
                process.terminate()
                try: process.wait(timeout=10)
                except subprocess.TimeoutExpired: process.kill(); process.wait()


def summarize(run):
    rows = run['frames']
    eligible = sum(r['eligible'] for r in rows)
    wall_span = rows[-1]['wall_received_s'] - rows[0]['wall_received_s']
    sim_span = rows[-1]['simulation_time_s'] - rows[0]['simulation_time_s']
    corner = [value for row in rows for value in row['corner_rmse_px']]
    translation = [value for row in rows for value in row['translation_error_m']]
    rotation = [value for row in rows for value in row['rotation_error_deg']]
    return {'profile': run['profile'], 'scenario': run['scenario'],
            'delivery_hz': (len(rows)-1)/wall_span if wall_span > 0 else None,
            'real_time_factor': sim_span/wall_span if wall_span > 0 else None,
            'sequence_gaps': rows[-1]['sequence'] - rows[0]['sequence'] - (len(rows)-1),
            'mean_corner_rmse_px': sum(corner)/len(corner) if corner else None,
            'mean_translation_error_m': sum(translation)/len(translation) if translation else None,
            'mean_rotation_error_deg': sum(rotation)/len(rotation) if rotation else None,
            'eligible': eligible, 'detected_eligible': sum(r['detected_eligible'] for r in rows),
            'recall': sum(r['detected_eligible'] for r in rows)/eligible if eligible else None,
            'partially_occluded': sum(r['partially_occluded'] for r in rows),
            'partially_occluded_matched': sum(r['partially_occluded_matched'] for r in rows),
            'eligible_by_level': {str(level): sum(t['visible_corners'] == 4 and t['level'] == level for r in rows for t in r['targets']) for level in (1, 2, 3)},
            'matched_by_level': {str(level): sum(t['visible_corners'] == 4 and t['level'] == level and t['matched'] for r in rows for t in r['targets']) for level in (1, 2, 3)},
            'fully_occluded': sum(r['fully_occluded'] for r in rows),
            'unmatched_id13_detections': sum(r['unmatched_id13_detections'] for r in rows),
            'mean_detection_ms': sum(r['latency_ms'] for r in rows)/len(rows),
            'max_robot_speed_mps': max(r['robot_speed_mps'] for r in rows),
            'max_visible_stone_speed_mps': max((t['stone_speed_mps'] for r in rows for t in r['targets']), default=0.0),
            'moving_stone_targets': sum(t['stone_speed_mps'] > .1 for r in rows for t in r['targets']),
            'moving_stone_matches': sum(t['stone_speed_mps'] > .1 and t['matched'] for r in rows for t in r['targets']),
            'truth_queue_drops': run['truth_queue_drops']}


def format_report(value, level=0, key=None):
    """Keep individual target observations compact while preserving readable frames."""
    indent = '  ' * level
    child_indent = '  ' * (level + 1)
    if isinstance(value, dict):
        if not value:
            return '{}'
        return '{\n' + ',\n'.join(child_indent + json.dumps(k) + ': ' + format_report(v, level + 1, k)
                                      for k, v in value.items()) + '\n' + indent + '}'
    if isinstance(value, list):
        if not value:
            return '[]'
        if key == 'targets':
            return '[\n' + ',\n'.join(child_indent + json.dumps(v, separators=(',', ':')) for v in value) + '\n' + indent + ']'
        if all(not isinstance(v, (list, dict)) for v in value):
            return json.dumps(value, separators=(',', ':'))
        return '[\n' + ',\n'.join(child_indent + format_report(v, level + 1) for v in value) + '\n' + indent + ']'
    return json.dumps(value)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--count', type=int, default=8)
    p.add_argument('--profiles', nargs='+', choices=PROFILES, default=PROFILES)
    p.add_argument('--scenarios', nargs='+', choices=SCENARIOS, default=list(SCENARIOS))
    p.add_argument('--output', type=Path, default=ROOT / 'validation/match-camera-results.json')
    args = p.parse_args()
    if args.count < 1:
        p.error('--count must be positive')
    runs = []
    for profile in args.profiles:
        for scenario in args.scenarios:
            result = run(profile, scenario, args.count)
            runs.append(result)
            print(json.dumps(summarize(result)), flush=True)
    report = {'opencv_version': cv2.__version__, 'runs': runs, 'summary': [summarize(r) for r in runs],
              'peak_rss_native_units': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
              'limitations': 'Visibility uses four physics rays and ignores alpha, transparent visual occluders and subpixel coverage; unmatched detections are not asserted false. Temporal errors reference the current instantaneous state, not an integrated exposure. Small sample and one host.'}
    args.output.write_text(format_report(report)+'\n')

if __name__ == '__main__':
    main()

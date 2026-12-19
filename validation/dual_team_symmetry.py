"""DUAL-TEAM-SENSOR-SYMMETRY-001 validation: run the scenarios, then summarise per-team measurements.

    python3 -m validation.dual_team_symmetry run OUT [scenario ...]     # needs a graphical session
    python3 -m validation.dual_team_symmetry analyze OUT                # writes OUT/summary.json and prints markdown
    python3 -m validation.dual_team_symmetry recording-check OUT        # ownership of the six recorded camera streams

Scenarios: nominal (640x360 30 Hz, dashboard, 1 capture/s), nominal_nodash (same without dashboard), reduced (320x180), hawkeye16 (all six cameras 4624x3472
10 Hz), disconnect (yellow leaves at 30 s), recording (lossless, six cameras). Every scenario runs the SAME
program for both teams (validation.bench_program --probe, public SDK only) with a different MATRIX_TEAM.
"""
import json
import pathlib
import statistics
import subprocess
import sys

BASE = json.loads(pathlib.Path('examples/match_starter/supervisor.json').read_text())
SCENARIOS = {
    'nominal': {'config': 'dual-team-symmetry.json', 'dashboard': True, 'timeout': 330},
    'nominal_nodash': {'config': 'dual-team-symmetry.json', 'dashboard': False, 'timeout': 330},
    'reduced': {'config': 'dual-team-reduced.json', 'dashboard': False, 'timeout': 330},
    'hawkeye16': {'config': 'dual-team-hawkeye-16mp.json', 'dashboard': False, 'timeout': 1500},
    'disconnect': {'config': 'dual-team-symmetry.json', 'dashboard': False, 'timeout': 330, 'yellow_extra': ['--leave-at', '30']},
    'recording': {'config': 'dual-team-recording.json', 'dashboard': False, 'timeout': 900, 'recording': True},
    # Same lossless recording with the two optional beacon-support cameras of each team enabled (five streams per team).
    'recording_sites': {'config': 'dual-team-recording.json', 'dashboard': False, 'timeout': 1200, 'recording': True, 'sites': True},
}
CAMERAS = ('central', 'lateral', 'robot')
SENSORS = CAMERAS + ('lidar', 'imu', 'wheel_encoders')


def write_recording_config(out, sites=False):
    """Lossless profile derived from the existing one, with each team owning its central camera."""
    data = json.loads(pathlib.Path('examples/configs/dual-camera-lossless.json').read_text())
    data['simulation']['central_camera_owner'] = 'per_team'
    if sites:
        for site in ('support_a', 'support_b'):
            data['simulation']['cameras'][site] = {'enabled': True, 'hz': 10, 'resolution_px': [320, 240]}
    path = out / ('dual-team-recording-sites.json' if sites else 'dual-team-recording.json')
    path.write_text(json.dumps(data, indent=1))
    return str(path)


def run(out, names):
    out = out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    for name in names or SCENARIOS:
        spec = SCENARIOS[name]
        folder = out / name
        folder.mkdir(parents=True, exist_ok=True)
        program = ['python3', '-m', 'validation.bench_program', '--out', str(folder / 'bench'), '--probe']
        config_path = write_recording_config(out, spec.get('sites', False)) if spec.get('recording') else 'res://examples/configs/' + spec['config']
        config = dict(BASE, headless=False, dashboard=spec['dashboard'], match_timeout_wall_s=spec['timeout'],
                      yellow=program + spec.get('yellow_extra', []), blue=program + spec.get('blue_extra', []),
                      sensor_config=config_path)
        if spec['dashboard']:
            config['dashboard_capture'] = str(folder / 'shots')
            config['godot_args'] = ['--dashboard-capture-every=1']
        if spec.get('recording'):
            config['observation_path'] = str(folder / 'session')
            config['lossless_cameras'] = True
        path = out / (name + '.config.json')
        path.write_text(json.dumps(config, indent=1))
        subprocess.run([sys.executable, '-m', 'validation.run_scenario', name, '--config', str(path), '--out', str(out),
                        '--timeout', str(spec['timeout'] + 30)])


def team_stats(report):
    """Per sensor: effective rate, delivered, lost (sequence gaps), loss %, latency mean/max (wall ms)."""
    rows = {}
    for sensor in SENSORS:
        count = report['counts'].get(sensor, 0)
        gaps = report['sequence_gaps'].get(sensor, 0)
        latency = report['latency_wall_ms'].get(sensor, {})
        rows[sensor] = {'rate_hz': report['rates_hz'].get(sensor), 'window_rate_hz': report['window_rates_hz'].get(sensor),
                        'delivered': count, 'gaps': gaps, 'loss_pct': round(100.0 * gaps / (count + gaps), 2) if count + gaps else None,
                        'latency_mean_ms': latency.get('mean'), 'latency_max_ms': latency.get('max'),
                        'max_age_s': report['max_age_s'].get(sensor)}
    return rows


def isolation_checks(reports):
    """What each program really received: identifiers, calibrations, images, values."""
    problems = []
    ids = {}
    for team, report in reports.items():
        probe = report.get('probe')
        if not probe:
            problems.append(f'{team}: no probe data (run with --probe)')
            continue
        if sorted(probe['inventory']['cameras']) != sorted(CAMERAS):
            problems.append(f'{team}: camera inventory {probe["inventory"]["cameras"]}')
        for sensor, identities in probe['identity'].items():
            for owner, match_session, session, frame_id, calibration_id in identities:
                if owner != team:
                    problems.append(f'{team}/{sensor}: owner_id {owner}')
                if session != probe['session_id']:
                    problems.append(f'{team}/{sensor}: session {session}')
                if match_session != probe['match_session_id']:
                    problems.append(f'{team}/{sensor}: match session {match_session}')
                if sensor in CAMERAS and calibration_id != probe['calibrations'][sensor]['calibration_id']:
                    problems.append(f'{team}/{sensor}: calibration id differs from the delivered calibration')
        for sensor in SENSORS:
            if sensor not in probe['identity']:
                problems.append(f'{team}: nothing received from {sensor}')
        for camera, record in probe['images'].items():
            if not record.get('jpeg_framing_ok') or record['distinct_images'] < 2:
                problems.append(f'{team}/{camera}: invalid or constant images')
        ids[team] = probe
    if len(ids) == 2:
        if ids['yellow']['session_id'] == ids['blue']['session_id']:
            problems.append('yellow and blue share a session id')
        if ids['yellow']['calibrations']['central']['calibration_id'] == ids['blue']['calibrations']['central']['calibration_id']:
            problems.append('the two central cameras have the same calibration id')
        for camera in CAMERAS:
            if ids['yellow']['images'].get(camera, {}).get('sha256_of_first_distinct') == ids['blue']['images'].get(camera, {}).get('sha256_of_first_distinct'):
                problems.append(f'{camera}: both teams received the same first image')
    return problems


def symmetry(stats):
    """Relative yellow/blue differences of the per-sensor measurements."""
    out = {}
    for sensor in SENSORS:
        y, b = stats['yellow'][sensor], stats['blue'][sensor]
        entry = {}
        if y['rate_hz'] and b['rate_hz']:
            entry['rate_diff_pct'] = round(100.0 * (y['rate_hz'] - b['rate_hz']) / max(y['rate_hz'], b['rate_hz']), 2)
        entry['gap_diff'] = y['gaps'] - b['gaps']
        if y['latency_mean_ms'] is not None and b['latency_mean_ms'] is not None:
            entry['latency_mean_diff_ms'] = round(y['latency_mean_ms'] - b['latency_mean_ms'], 1)
        out[sensor] = entry
    return out


def analyze(out):
    out = out.resolve()
    summary = {}
    for name in SCENARIOS:
        bench = out / name / 'bench'
        if not (bench / 'yellow.json').exists() or not (bench / 'blue.json').exists():
            continue
        reports = {team: json.loads((bench / f'{team}.json').read_text()) for team in ('yellow', 'blue')}
        procs = out / name / 'procs.jsonl'
        resources = None
        if procs.exists():
            godot_cpu, godot_rss = [], []
            for line in procs.read_text().splitlines():
                for proc in json.loads(line)['procs']:
                    if proc['kind'] == 'godot':
                        godot_cpu.append(proc['cpu'])
                        godot_rss.append(proc['rss_mb'])
            if godot_cpu:
                resources = {'godot_cpu_mean_pct': round(statistics.mean(godot_cpu), 1), 'godot_rss_peak_mb': round(max(godot_rss))}
        stats = {team: team_stats(report) for team, report in reports.items()}
        summary[name] = {
            'sim_s': {team: report.get('sim_s') for team, report in reports.items()},
            'wall_s': {team: round(report.get('wall_s', 0), 1) for team, report in reports.items()},
            'final': {team: report.get('final_status') for team, report in reports.items()},
            'left_early': {team: report.get('left_early') for team, report in reports.items()},
            'stats': stats, 'symmetry': symmetry(stats), 'resources': resources,
            'camera_packets_dropped_by_sdk': {team: report.get('camera_dropped_packets') for team, report in reports.items()},
            'isolation_problems': isolation_checks(reports) if name != 'disconnect' else None,
            'image_sizes': {team: {cam: rec['size'] for cam, rec in report.get('probe', {}).get('images', {}).items()} for team, report in reports.items()},
        }
    (out / 'summary.json').write_text(json.dumps(summary, indent=1))
    for name, item in summary.items():
        print(f'\n### {name}  (sim s {item["sim_s"]}, wall s {item["wall_s"]}, resources {item["resources"]})')
        print('| sensor | Hz Y | Hz B | Δ% | delivered Y/B | gaps Y/B | loss % Y/B | latency mean ms Y/B | latency max ms Y/B |')
        print('|---|---|---|---|---|---|---|---|---|')
        for sensor in SENSORS:
            y, b = item['stats']['yellow'][sensor], item['stats']['blue'][sensor]
            diff = item['symmetry'][sensor].get('rate_diff_pct')
            print(f"| {sensor} | {y['rate_hz']} | {b['rate_hz']} | {diff} | {y['delivered']}/{b['delivered']} | {y['gaps']}/{b['gaps']} | "
                  f"{y['loss_pct']}/{b['loss_pct']} | {y['latency_mean_ms']}/{b['latency_mean_ms']} | {y['latency_max_ms']}/{b['latency_max_ms']} |")
        print('isolation problems:', item['isolation_problems'])


def recording_check(out, scenario='recording'):
    """Replay the recorded session: every sample is checksum- and identity-verified by the replay source; then check
    that each of the six camera streams exists under its own owner with that owner's calibration."""
    from collections import Counter
    from sensor_foundations.match_recording import MatchReplaySource, validate_match_recording
    from sensor_foundations.contracts import CameraFrame
    session = pathlib.Path(out).resolve() / scenario / 'session'
    errors = list(validate_match_recording(session))
    counts, calibration_ids, owners_seen = Counter(), {}, Counter()
    source = MatchReplaySource(session)
    try:
        for observation in source.observations():
            sample = observation.measurement
            owners_seen[observation.owner] += 1
            key = (observation.owner, sample.metadata.sensor_id)
            counts[key] += 1
            if isinstance(sample, CameraFrame):
                if sample.metadata.owner_id != observation.owner:
                    errors.append(f'{key}: frame owner {sample.metadata.owner_id}')
                calibration_ids.setdefault(key, set()).add(sample.calibration_id)
                if not sample.image.startswith(b'\xff\xd8'):
                    errors.append(f'{key}: not a JPEG')
    finally:
        source.close()
    for owner in ('yellow', 'blue'):
        cameras = CAMERAS + tuple(c for c in ('support_a', 'support_b') if c in source.calibrations_by_owner[owner])
        for sensor in SENSORS + cameras[3:]:
            if not counts[(owner, sensor)]:
                errors.append(f'no {sensor} recorded for {owner}')
        for camera in cameras:
            expected = source.calibrations_by_owner[owner][camera].calibration_id
            if calibration_ids.get((owner, camera)) != {expected}:
                errors.append(f'{owner}/{camera}: recorded calibration ids {calibration_ids.get((owner, camera))} != {expected}')
    if owners_seen.get('shared'):
        errors.append('a shared stream was recorded although each team owns its central camera')
    if source.calibrations_by_owner['yellow']['central'].calibration_id == source.calibrations_by_owner['blue']['central'].calibration_id:
        errors.append('both central cameras share a calibration id')
    result = {'errors': errors, 'counts': {f'{o}/{s}': n for (o, s), n in sorted(counts.items())},
              'camera_calibration_ids': {f'{o}/{s}': sorted(v) for (o, s), v in sorted(calibration_ids.items())}}
    (session.parent / 'recording-check.json').write_text(json.dumps(result, indent=1))
    print(json.dumps(result, indent=1))
    return 1 if errors else 0


if __name__ == '__main__':
    action, directory, *rest = sys.argv[1:]
    if action == 'run':
        run(pathlib.Path(directory), rest)
    elif action == 'analyze':
        analyze(pathlib.Path(directory))
    elif action == 'recording-check':
        sys.exit(recording_check(directory, *(rest[:1] or ['recording'])))
    else:
        raise SystemExit(__doc__)

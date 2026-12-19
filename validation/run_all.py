"""Generate and run the MATCH-SDK-READINESS-001 validation scenarios sequentially.

    python3 -m validation.run_all OUT_DIR [scenario ...]
"""
import json
import pathlib
import subprocess
import sys

BASE = json.loads(pathlib.Path('examples/match_starter/supervisor.json').read_text())


def scenario(out, name, sensor_config=None, dashboard=False, blue_extra=(), extra=None, capture=False):
    prog = ['python3', '-m', 'validation.bench_program', '--out', str(out / name / 'bench')]
    cfg = dict(BASE, headless=False, dashboard=dashboard, match_timeout_wall_s=300,
               yellow=prog, blue=prog + list(blue_extra))
    if sensor_config:
        cfg['sensor_config'] = sensor_config if sensor_config.startswith('/') else 'res://examples/configs/' + sensor_config
    if capture:
        cfg['dashboard_capture'] = str(out / name / 'shots')
    cfg.update(extra or {})
    path = out / (name + '.config.json')
    path.write_text(json.dumps(cfg, indent=1))
    return path


def derived_config(out, source, central_owner=None):
    data = json.loads(pathlib.Path('examples/configs/' + source).read_text())
    if central_owner:
        data['simulation']['central_camera_owner'] = central_owner
    path = out / ('derived-' + source)
    path.write_text(json.dumps(data, indent=1))
    return str(path)


def main():
    out = pathlib.Path(sys.argv[1]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    only = set(sys.argv[2:])
    plans = {
        'central_on': lambda: scenario(out, 'central_on', derived_config(out, 'nominal.json', 'both'), dashboard=True, capture=True),
        'baseline_off': lambda: scenario(out, 'baseline_off', 'nominal.json'),
        'baseline_on': lambda: scenario(out, 'baseline_on', 'nominal.json', dashboard=True, capture=True),
        'degraded_on': lambda: scenario(out, 'degraded_on', 'stress.json', dashboard=True, capture=True),
        'hawkeye_off': lambda: scenario(out, 'hawkeye_off', derived_config(out, 'hawkeye-16mp.json', 'both')),
        'hawkeye_on': lambda: scenario(out, 'hawkeye_on', derived_config(out, 'hawkeye-16mp.json', 'both'), dashboard=True, capture=True),
        'disconnect': lambda: scenario(out, 'disconnect', 'nominal.json', dashboard=True, blue_extra=['--leave-at', '30']),
        'recording': lambda: scenario(out, 'recording', 'dual-camera-lossless.json',
                                      extra={'sensor_config': 'res://examples/configs/dual-camera-lossless.json',
                                             'observation_path': str(out / 'recording' / 'session'), 'lossless_cameras': True}),
    }
    for name, make in plans.items():
        if only and name not in only:
            continue
        (out / name).mkdir(parents=True, exist_ok=True)
        config = make()
        subprocess.run([sys.executable, '-m', 'validation.run_scenario', name, '--config', str(config), '--out', str(out)])
        if name != 'disconnect':
            subprocess.run([sys.executable, '-m', 'validation.check_symmetry', str(out / name)])


if __name__ == '__main__':
    main()

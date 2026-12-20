#!/usr/bin/env python3
"""Run closed-loop Mecanum/camera/IMU cases in isolated Godot processes."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
MODES = ('camera', 'camera_odom', 'camera_range', 'camera_tof')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', required=True)
    p.add_argument('--seeds', type=int, nargs='+', required=True)
    p.add_argument('--profiles', nargs='+', choices=('nominal', 'stress'), required=True)
    p.add_argument('--timeout', type=float, default=25)
    a = p.parse_args()
    out = Path(a.out).resolve()
    out.mkdir(parents=True, exist_ok=False)
    paths = ['hardware_lab/closed_loop_mecanum.gd', 'drivetrain.gd', 'mecanum.gd', 'imu.gd',
             'dynamics_profiles.json', 'hardware_lab/directional_sensor.gd', 'hardware_lab/multizone_sensor.gd']
    manifest = {'source_sha256': {s: hashlib.sha256((ROOT / s).read_bytes()).hexdigest() for s in paths},
                'seeds': a.seeds, 'profiles': a.profiles, 'modes': MODES,
                'camera': 'rendered 160x120; ideal white-marker segmentation',
                'note': 'wheel counts sampled at 60 Hz; IMU latency not modelled; direct yaw rotation'}
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2))
    for path in paths:
        dst = out / 'source' / path
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_bytes((ROOT / path).read_bytes())
    rows = []
    for profile in a.profiles:
        for seed in a.seeds:
            for mode in MODES:
                name = f'{profile}_{mode}_s{seed}'
                cmd = ['godot', '--fixed-fps', '60', '--disable-vsync', '--resolution', '320x240',
                       '--log-file', str(out / (name + '.engine.log')), '--path', str(ROOT),
                       '--script', 'res://hardware_lab/closed_loop_mecanum.gd', '--',
                       '--probe-seed=' + str(seed), '--probe-mode=' + mode, '--probe-dynamics=' + profile]
                print('START', name, flush=True)
                try:
                    proc = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=a.timeout)
                    code, output = proc.returncode, proc.stdout + proc.stderr
                except subprocess.TimeoutExpired as exc:
                    code = 'timeout'
                    output = (exc.stdout or b'').decode(errors='replace') if isinstance(exc.stdout, bytes) else (exc.stdout or '')
                (out / (name + '.log')).write_text(output)
                lines = [x for x in output.splitlines() if x.startswith('CLOSED_LOOP_MECANUM ')]
                result = None
                if code == 0 and len(lines) == 1:
                    result = json.loads(lines[0][len('CLOSED_LOOP_MECANUM '):])['results'][0]
                rows.append({'profile': profile, 'seed': seed, 'mode': mode, 'exit': code, 'result': result})
                (out / 'results.json').write_text(json.dumps(rows, indent=2))
                print('DONE', name, code, result, flush=True)
    return 0 if all(r['exit'] == 0 and r['result'] is not None for r in rows) else 1


if __name__ == '__main__':
    sys.exit(main())

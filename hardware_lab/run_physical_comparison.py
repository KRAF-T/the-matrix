#!/usr/bin/env python3
"""Run each rendered camera scenario in a fresh Godot process; keep failures explicit."""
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
    p.add_argument('--timeout', type=float, default=30)
    a = p.parse_args()
    out = Path(a.out).resolve()
    out.mkdir(parents=True, exist_ok=False)
    source = ROOT / 'hardware_lab/closed_loop_physical.gd'
    (out / 'manifest.json').write_text(json.dumps({
        'script_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
        'seeds': a.seeds, 'modes': MODES, 'camera': 'rendered 160x120; white marker segmentation',
        'note': 'CharacterBody translation with collision; direct yaw rotation; simulated gyro for heading hold; truth only used in evaluation',
    }, indent=2))
    rows = []
    for seed in a.seeds:
        for mode in MODES:
            name = f'{mode}_s{seed}'
            cmd = ['godot', '--fixed-fps', '60', '--disable-vsync', '--resolution', '320x240',
                   '--log-file', str(out / (name + '.engine.log')), '--path', str(ROOT),
                   '--script', 'res://hardware_lab/closed_loop_physical.gd', '--',
                   '--probe-seed=' + str(seed), '--probe-mode=' + mode]
            print('START', name, flush=True)
            try:
                proc = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=a.timeout)
                code, output = proc.returncode, proc.stdout + proc.stderr
            except subprocess.TimeoutExpired as exc:
                code = 'timeout'
                output = (exc.stdout or b'').decode(errors='replace') if isinstance(exc.stdout, bytes) else (exc.stdout or '')
            (out / (name + '.log')).write_text(output)
            lines = [x for x in output.splitlines() if x.startswith('CLOSED_LOOP_PHYSICAL ')]
            result = None
            if code == 0 and len(lines) == 1:
                result = json.loads(lines[0][len('CLOSED_LOOP_PHYSICAL '):])['results'][0]
            rows.append({'seed': seed, 'mode': mode, 'exit': code, 'result': result})
            (out / 'results.json').write_text(json.dumps(rows, indent=2))
            print('DONE', name, code, result, flush=True)
    return 0 if all(r['exit'] == 0 and r['result'] is not None for r in rows) else 1


if __name__ == '__main__':
    sys.exit(main())

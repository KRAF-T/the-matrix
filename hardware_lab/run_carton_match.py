#!/usr/bin/env python3
"""Run one headless autonomous carton match with portable configuration paths."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--profile', choices=('ideal', 'nominal'), default='nominal')
    parser.add_argument('--seed', type=int, default=6)
    parser.add_argument('--realtime', action='store_true', help='do not accelerate simulated time')
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    sensors = json.loads((ROOT / 'hardware_lab/configs' / f'carton_match_{args.profile}.json').read_text())
    sensors['simulation']['random_seed'] = args.seed
    (out / 'sensors.json').write_text(json.dumps(sensors, indent=2) + '\n')
    yellow = 'carton_autonomous_controller.py' if args.profile == 'ideal' else 'carton_autonomous_range_scan.py'
    config = {
        'godot': str(ROOT / 'hardware_lab/godot_jolt.py'), 'mode': 'dual',
        'yellow': [sys.executable, str(ROOT / 'hardware_lab' / yellow), '--carry-profile', 'gentle', '--log', str(out / 'yellow.jsonl')],
        'blue': [sys.executable, str(ROOT / 'hardware_lab/carton_match_controller.py'), '--log', str(out / 'blue.jsonl')],
        'command_port': 30766, 'camera_port': 30765, 'supervisor_port': 30770,
        'headless': True, 'dashboard': False, 'engine_args': [],
        'godot_args': ['--evaluation', '--evaluation-carton-trace', '--experimental-stack-gripper=yellow', '--experimental-range-sensors'],
        'sensor_config': str(out / 'sensors.json'), 'final_score': True,
        'startup_timeout_wall_s': 45, 'match_timeout_wall_s': 180,
        'evaluation_trace': str(out / 'truth.jsonl'),
    }
    if not args.realtime:
        config['fixed_fps'] = 120
    (out / 'supervisor.json').write_text(json.dumps(config, indent=2) + '\n')
    with (out / 'supervisor.out').open('w') as log:
        result = subprocess.run([sys.executable, str(ROOT / 'match_supervisor.py'), str(out / 'supervisor.json')],
                                cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
    if result.returncode:
        raise SystemExit(f'match failed ({result.returncode}); see {out / "supervisor.out"}')
    result = subprocess.run([sys.executable, str(ROOT / 'hardware_lab/analyze_carton_match.py'), str(out)], cwd=ROOT)
    if result.returncode:
        raise SystemExit(f'match did not satisfy analysis requirements; inspect {out}')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Paired active-opponent series: both colours, same seeds and physical profiles."""
import argparse
import hashlib
import json
from pathlib import Path
import signal
import shutil
import socket
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
REFERENCE = 'hardware_lab/configs/range_stack_match.json'
VARIANT = 'hardware_lab/configs/range_stack_match.json'


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', required=True)
    p.add_argument('--seeds', type=int, nargs='+', required=True)
    p.add_argument('--profiles', nargs='+', choices=('nominal', 'stress'), required=True)
    p.add_argument('--variant', choices=('range', 'tof', 'beacon'), default='range')
    p.add_argument('--resume', action='store_true', help='resume a matching interrupted series')
    a = p.parse_args()
    global VARIANT
    VARIANT = {'range': 'hardware_lab/configs/range_stack_match.json', 'tof': 'hardware_lab/configs/tof_stack_match.json', 'beacon': 'hardware_lab/configs/range_beacon_dual_match.json'}[a.variant]
    out = Path(a.out).resolve()
    if a.resume:
        if not (out / 'manifest.json').exists():
            p.error('cannot resume without an existing manifest')
    else:
        out.mkdir(parents=True, exist_ok=False)
    diff = subprocess.check_output(['git', 'diff', '--binary'], cwd=ROOT)
    paths = ['arena.gd', 'gripper.gd', 'hardware_lab/stack_gripper.gd', 'hardware_lab/stack_strategy.py',
             'hardware_lab/stack_clear_strategy.py', 'hardware_lab/range_stack_strategy.py', REFERENCE, VARIANT, 'hardware_lab/configs/range_stack_match.json', 'hardware_lab/configs/range_beacon_match.json', 'autonomy/controller.py', 'autonomy/strategy.py', 'autonomy/interface.py', 'autonomy/config.py',
             'hardware_lab/configs/stack_match.json', 'examples/configs/dual-team-reduced.json',
             'dynamics_profiles.json', 'hardware_lab/beacon_dual_series.py', 'hardware_lab/guided_gripper.gd',
             'hardware_lab/match_sensors.gd', 'hardware_lab/directional_sensor.gd',
             'hardware_lab/multizone_sensor.gd', 'hardware_lab/contact_sensor.gd', 'match_sdk/lab.py']
    manifest = {'revision': subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
                'tracked_patch_sha256': hashlib.sha256(diff).hexdigest(),
                'source_sha256': {s: hashlib.sha256((ROOT / s).read_bytes()).hexdigest() for s in paths},
                'seeds': a.seeds, 'profiles': a.profiles, 'assignments': ['yellow', 'blue'],
                'opponent': 'active autonomous range stack without beacon; both use stack grippers', 'variant': a.variant, 'score': 'partial',
                'physics_variation': 'drivetrain/IMU/encoder profiles; carton friction remains uncalibrated'}
    if a.resume:
        previous = json.loads((out / 'manifest.json').read_text())
        if previous != manifest:
            raise RuntimeError('source, configuration, seeds or profiles changed; start a new series')
    else:
        (out / 'tracked.patch').write_bytes(diff)
        (out / 'manifest.json').write_text(json.dumps(manifest, indent=2))
        for path in paths:
            destination = out / 'source' / path
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(ROOT / path, destination)
    wrapper = out / 'godot-wrapper.sh'
    wrapper.write_text('#!/bin/sh\nexec godot --log-file /tmp/cdr-dual-series-godot.log "$@"\n')
    wrapper.chmod(0o755)
    summary = out / 'summary.json'
    rows = json.loads(summary.read_text()) if a.resume and summary.exists() else []
    finished = {(r['profile'], r['seed'], r['variant_team']) for r in rows}
    for profile in a.profiles:
        for seed in a.seeds:
            for variant_team in ('yellow', 'blue'):
                if (profile, seed, variant_team) in finished:
                    continue
                stem = f'{profile}_s{seed}_{variant_team}'
                case = out / stem
                retry = 0
                while case.exists():
                    retry += 1
                    case = out / f'{stem}_retry{retry}'
                case.mkdir()
                sensor = json.loads((ROOT / 'examples/configs/dual-team-reduced.json').read_text())
                sensor['simulation']['random_seed'] = seed
                sensor['simulation']['dynamics_profile'] = profile
                sensor['simulation']['camera_profiles']['beacon_validation'] = {'resolution_px': [1280, 720], 'hz': 5}
                sensor['simulation']['cameras']['central']['profile'] = 'beacon_validation'
                sensor['simulation']['cameras']['lateral']['profile'] = 'beacon_validation'
                sensor['simulation']['experimental_hardware'] = {team: {name: {'position_m': [0, .055, -.15]} for name in ('front_range', 'front_tof')} for team in ('yellow', 'blue')}
                sensor_path = case / 'sensors.json'
                sensor_path.write_text(json.dumps(sensor, indent=2))
                command_port, camera_port, supervisor_port = 29766, 29765, 29770
                # Avoid attaching to a pre-existing server; sockets are released before launch.
                probes = []
                try:
                    for port in (command_port, command_port + 1, camera_port, camera_port + 3, supervisor_port):
                        sock = socket.socket(); sock.bind(('127.0.0.1', port)); probes.append(sock)
                finally:
                    for sock in probes: sock.close()
                commands = {}
                for team in ('yellow', 'blue'):
                    config = VARIANT if team == variant_team else REFERENCE
                    commands[team] = [sys.executable, '-m', 'autonomy.program', '--config', config,
                                      '--log', str(case / (team + '.jsonl'))]
                config = {'mode': 'dual', **commands, 'godot': str(wrapper), 'headless': False,
                          'command_port': command_port, 'camera_port': camera_port,
                          'supervisor_port': supervisor_port, 'startup_timeout_wall_s': 60,
                          'match_timeout_wall_s': 330, 'sensor_config': str(sensor_path),
                          'godot_args': ['--evaluation', '--experimental-stack-gripper', '--experimental-range-sensors'], 'final_score': True}
                (case / 'supervisor.json').write_text(json.dumps(config, indent=2))
                print('START', profile, seed, variant_team, flush=True)
                with (case / 'output.log').open('w') as log:
                    proc = subprocess.Popen([sys.executable, 'match_supervisor.py', str(case / 'supervisor.json')],
                                            cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
                    try:
                        code = proc.wait(timeout=420)
                    except (KeyboardInterrupt, subprocess.TimeoutExpired) as exc:
                        proc.send_signal(signal.SIGINT)
                        try: proc.wait(timeout=15)
                        except subprocess.TimeoutExpired: proc.kill(); proc.wait()
                        if isinstance(exc, KeyboardInterrupt): raise
                        code = 'timeout'
                score = None
                for line in (case / 'output.log').read_text(errors='replace').splitlines():
                    try: record = json.loads(line)
                    except json.JSONDecodeError: continue
                    if record.get('event') == 'score': score = record
                row = {'profile': profile, 'seed': seed, 'variant_team': variant_team,
                       'exit': code, 'case': case.name, 'score': score if code == 0 else None}
                rows.append(row)
                summary.write_text(json.dumps(rows, indent=2))
                print('DONE', json.dumps(row), flush=True)
    return 0 if all(row['exit'] == 0 and row['score'] is not None for row in rows) else 1


if __name__ == '__main__':
    sys.exit(main())

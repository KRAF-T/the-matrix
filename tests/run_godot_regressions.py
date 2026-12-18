"""Run Godot regression scripts with their required modes and fixtures."""
import socket
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LEGACY_PHYSICS = {'dual_gripper_contention', 'collisions', 'gripper', 'gripper_border', 'gripper_collision',
                  'gripper_geometry', 'match_controls', 'match_zone', 'mecanum', 'opponent_collision'}
GRAPHICAL = {'camera_effects_render', 'camera_scene_motion'}
FIXTURES = {'configuration': 'configuration.json', 'camera_crop': 'camera-crop.json',
            'camera_degradation': 'camera-degradation.json', 'camera_effects_config': 'camera-effects.json',
            'camera_profile_config': 'camera-profile-test.json'}


def unused_port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


def main():
    failures = []
    with tempfile.TemporaryDirectory() as tmp:
        for script in sorted((ROOT / 'tests').glob('*.gd')):
            name = script.stem
            command_port = unused_port()
            stream_port = unused_port()
            while (stream_port in (command_port, command_port + 1)
                   or stream_port + 3 in (command_port, command_port + 1)
                   or command_port == 65535 or stream_port > 65532):
                command_port, stream_port = unused_port(), unused_port()
            flags = ['--physics'] if name in LEGACY_PHYSICS else ['--sensor-foundations', '--clean',
                f'--command-port={command_port}', f'--stream-port={stream_port}']
            if name == 'dual_robot_controls':
                flags.append('--dual-robot')
            if name in ('camera_truth', 'sensor_combined_integration'):
                flags.append('--evaluation')
            if name == 'camera_truth':
                flags.append('--camera-evaluation')
            if name in FIXTURES:
                flags.append('--sensor-config=res://tests/fixtures/' + FIXTURES[name])
            command = ['godot'] + ([] if name in GRAPHICAL else ['--headless']) + [
                '--path', str(ROOT), '--log-file', str(Path(tmp) / (name + '.log')),
                '--fixed-fps', '120', '--script', 'res://tests/' + script.name, '--', *flags]
            try:
                result = subprocess.run(command, capture_output=True, text=True, timeout=60)
                output = result.stdout + result.stderr
                ok = result.returncode == 0 and 'SCRIPT ERROR:' not in output
            except subprocess.TimeoutExpired:
                ok, output = False, 'timed out after 60 seconds'
            print(('PASS ' if ok else 'FAIL ') + name, flush=True)
            if not ok:
                failures.append((name, output))
    for name, output in failures:
        print('\n--- ' + name + ' ---\n' + output)
    print(f'{len(list((ROOT / "tests").glob("*.gd"))) - len(failures)} passed; {len(failures)} failed')
    return bool(failures)


if __name__ == '__main__':
    raise SystemExit(main())

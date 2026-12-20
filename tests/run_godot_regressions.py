"""Run Godot regression scripts with their required modes and fixtures."""
import socket
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LEGACY_PHYSICS = {'dual_gripper_contention', 'collisions', 'gripper', 'gripper_stack', 'gripper_border', 'gripper_collision',
                  'gripper_geometry', 'match_controls', 'match_zone', 'mecanum', 'opponent_collision'}
GRAPHICAL = {'camera_effects_render', 'camera_scene_motion', 'lossless_camera_smoke'}
FIXTURES = {'lossless_camera_smoke': 'lossless-cameras.json', 'dual_camera_geometry': 'dual-dynamics.json', 'dual_dynamics_config': 'dual-dynamics.json', 'dual_lidar_config': 'dual-lidar.json', 'configuration': 'configuration.json', 'camera_crop': 'camera-crop.json',
            'camera_degradation': 'camera-degradation.json', 'camera_effects_config': 'camera-effects.json',
            'camera_profile_config': 'camera-profile-test.json', 'camera_blue_config': 'four-cameras.json', 'dual_team_cameras': 'dual-team-symmetry.json', 'dual_team_supports': 'dual-team-all-supports.json', 'revd_integration': 'revd.json', 'revd_dual_geometry': 'revd.json'}


def unused_port_pair(offset):
    # Dual mode also binds the adjacent command port and stream port + 3.
    for _ in range(100):
        with socket.socket() as first:
            first.bind(('127.0.0.1', 0))
            port = first.getsockname()[1]
            if port + offset > 65535:
                continue
            try:
                with socket.socket() as second:
                    second.bind(('127.0.0.1', port + offset))
                    return port
            except OSError:
                continue
    raise RuntimeError('unable to find a free port pair')


def main():
    failures = []
    with tempfile.TemporaryDirectory() as tmp:
        for script in sorted((ROOT / 'tests').glob('*.gd')):
            name = script.stem
            command_port = unused_port_pair(1)
            stream_port = unused_port_pair(3)
            while (stream_port in (command_port, command_port + 1)
                   or stream_port + 3 in (command_port, command_port + 1)
                   or command_port == 65535 or stream_port > 65532):
                command_port, stream_port = unused_port_pair(1), unused_port_pair(3)
            flags = ['--physics'] if name in LEGACY_PHYSICS else ['--sensor-foundations', '--clean',
                f'--command-port={command_port}', f'--stream-port={stream_port}']
            if name == 'dual_idle':
                flags.append('--dual-idle')
            if name == 'lossless_camera_smoke':
                supervisor_port = unused_port_pair(1)
                while supervisor_port in (command_port, command_port + 1, stream_port, stream_port + 3):
                    supervisor_port = unused_port_pair(1)
                flags.extend(['--dual-robot', '--lossless-cameras',
                              f'--supervisor-port={supervisor_port}', '--supervisor-nonce=regression'])
            if name in ('bridge_motion_queue', 'dual_robot_controls', 'wheel_commands', 'dual_dynamics', 'dual_sensor_effects', 'dual_lidar_fidelity', 'dual_lidar_config', 'dual_collisions', 'dual_dynamics_config', 'dual_camera_geometry', 'dual_team_cameras', 'dual_team_supports', 'revd_dual_geometry'):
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

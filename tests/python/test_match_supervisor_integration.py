"""Exercise supervisor startup, controller failures, and status isolation."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from test_dual_lifecycle_integration import ports


def allocate():
    command, camera, supervisor = ports(1), ports(3), ports(1)
    while len({command, command + 1, camera, camera + 3, supervisor}) != 5:
        command, camera, supervisor = ports(1), ports(3), ports(1)
    return command, camera, supervisor


@unittest.skipUnless(os.environ.get('RUN_GODOT_INTEGRATION') == '1', 'requires Godot and local TCP ports')
class SupervisorTest(unittest.TestCase):
    def run_config(self, config, path):
        path.write_text(json.dumps(config))
        return subprocess.run([sys.executable, 'match_supervisor.py', str(path)], capture_output=True, text=True, timeout=20)

    def test_controller_failure_stops_other_process(self):
        command, camera, supervisor = allocate()
        with tempfile.TemporaryDirectory() as tmp:
            pidfile = Path(tmp) / 'pid'
            code = "import os,time,pathlib;pathlib.Path(os.environ['PID_FILE']).write_text(str(os.getpid()));time.sleep(20)"
            previous = os.environ.get('PID_FILE')
            os.environ['PID_FILE'] = str(pidfile)
            self.addCleanup(lambda: os.environ.pop('PID_FILE', None) if previous is None else os.environ.__setitem__('PID_FILE', previous))
            blue = "import time,sys;time.sleep(.4);sys.exit(7)"
            config = {'mode': 'dual', 'yellow': [sys.executable, '-c', code], 'blue': [sys.executable, '-c', blue],
                      'command_port': command, 'camera_port': camera, 'supervisor_port': supervisor,
                      'startup_timeout_wall_s': 5}
            result = self.run_config(config, Path(tmp) / 'config.json')
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('blue controller exited with status 7', result.stderr)
            self.assertTrue(pidfile.exists())
            with self.assertRaises(ProcessLookupError):
                os.kill(int(pidfile.read_text()), 0)
            with self.assertRaises(OSError):
                socket.create_connection(('127.0.0.1', supervisor), timeout=.2)

    def test_ready_timeout_is_wall_clock(self):
        command, camera, supervisor = allocate()
        with tempfile.TemporaryDirectory() as tmp:
            config = {'mode': 'idle', 'yellow': [sys.executable, '-c', 'import time;time.sleep(20)'],
                      'command_port': command, 'camera_port': camera, 'supervisor_port': supervisor,
                      'startup_timeout_wall_s': 1}
            result = self.run_config(config, Path(tmp) / 'config.json')
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('controllers did not become ready', result.stderr)

    def test_readonly_endpoint_does_not_accept_global_commands(self):
        command, camera, supervisor = allocate()
        proc = subprocess.Popen(['godot', '--headless', '--path', '.', '--log-file', '/tmp/supervisor-test.log', '--',
                                 '--sensor-foundations', '--dual-idle', '--clean', f'--command-port={command}',
                                 f'--stream-port={camera}', f'--supervisor-port={supervisor}', '--supervisor-nonce=test-nonce'],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: (proc.terminate(), proc.wait(timeout=10)) if proc.poll() is None else None)
        for _ in range(100):
            try:
                sock = socket.create_connection(('127.0.0.1', supervisor), timeout=1)
                break
            except OSError:
                if proc.poll() is not None:
                    self.fail('simulator failed to start')
                time.sleep(.05)
        else:
            self.fail('supervisor endpoint unavailable')
        with sock, sock.makefile('rb') as stream:
            sock.sendall(b'{"action":"start","nonce":"test-nonce"}\n')
            self.assertFalse(json.loads(stream.readline())['ok'])
            sock.sendall(b'{"action":"status","nonce":"wrong"}\n')
            response = json.loads(stream.readline())
            self.assertFalse(response['ok'])
            self.assertNotIn('session_id', response)
            sock.sendall(b'{"action":"status","nonce":"test-nonce"}\n')
            status = json.loads(stream.readline())
            self.assertEqual(status['lifecycle'], 'waiting')
            self.assertEqual(status['time'], 0)

    def test_idle_match_reaches_100_simulated_seconds(self):
        command, camera, supervisor = allocate()
        code = ("import os,time;from sensor_foundations.simulation import SimulationConnection;"
                "c=SimulationConnection(port=int(os.environ['MATRIX_COMMAND_PORT']));c.start();"
                "s=c.request('status');"
                "exec(\"while not s['ended']:\\n time.sleep(.1)\\n s=c.request('status')\");c.close()")
        with tempfile.TemporaryDirectory() as tmp:
            config = {'mode': 'idle', 'yellow': [sys.executable, '-c', code], 'fixed_fps': 120,
                      'command_port': command, 'camera_port': camera, 'supervisor_port': supervisor,
                      'startup_timeout_wall_s': 10, 'match_timeout_wall_s': 150}
            path = Path(tmp) / 'config.json'
            path.write_text(json.dumps(config))
            result = subprocess.run([sys.executable, 'match_supervisor.py', str(path)], capture_output=True,
                                    text=True, timeout=170)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            states = [json.loads(line) for line in result.stdout.splitlines() if line.startswith('{')]
            self.assertEqual(states[-1]['lifecycle'], 'ended')
            self.assertEqual(states[-1]['end_reason'], 'duration_elapsed')
            self.assertEqual(states[-1]['time'], 100.0)

    def test_two_starter_programs_use_assigned_ports(self):
        command, camera, supervisor = allocate()
        with tempfile.TemporaryDirectory() as tmp:
            config = {'mode': 'dual', 'yellow': [sys.executable, '-m', 'examples.match_starter.main'],
                      'blue': [sys.executable, '-m', 'examples.match_starter.main'],
                      'command_port': command, 'camera_port': camera, 'supervisor_port': supervisor,
                      'startup_timeout_wall_s': 10, 'match_timeout_wall_s': 4,
                      'observation_path': str(Path(tmp) / 'observations')}
            result = self.run_config(config, Path(tmp) / 'config.json')
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('match exceeded wall-clock deadline', result.stderr)
            self.assertIn('"lifecycle": "running"', result.stdout)
            # Both starters connected on their assigned ports, saw the match start and ran their first phase
            # before the wall-clock deadline (the full starter needs ~15 s, longer than this 4 s deadline).
            self.assertIn('team yellow', result.stderr)
            self.assertIn('team blue', result.stderr)
            self.assertGreaterEqual(result.stderr.count('--- read sensors (t=0.0 s'), 2, result.stderr)
            from sensor_foundations.match_recording import MatchReplaySource, validate_match_recording
            recorded = MatchReplaySource(Path(tmp) / 'observations')
            events = list(recorded.events())
            self.assertEqual({event['owner'] for event in events if event['kind'] == 'command'}, {'yellow', 'blue'})
            self.assertEqual({event['owner'] for event in events if event['kind'] == 'actuator'}, {'yellow', 'blue'})
            observations = list(recorded.observations())
            self.assertEqual({item.owner for item in observations}, {'yellow', 'blue'})
            self.assertTrue({'imu', 'wheel_encoders', 'lidar'} <= {item.measurement.metadata.sensor_id for item in observations})
            self.assertIn('recording is incomplete', validate_match_recording(Path(tmp) / 'observations'))

    def test_foreign_status_endpoint_never_launches_controller(self):
        import threading
        command, camera, supervisor = allocate()
        with tempfile.TemporaryDirectory() as tmp, socket.socket() as listener:
            listener.bind(('127.0.0.1', supervisor))
            listener.listen(1)
            listener.settimeout(10)
            marker = Path(tmp) / 'controller-started'
            def foreign_endpoint():
                try:
                    client, _ = listener.accept()
                    with client:
                        client.recv(4096)
                        client.sendall(b'{"ok":false}\n')
                except OSError:
                    pass
            thread = threading.Thread(target=foreign_endpoint, daemon=True)
            thread.start()
            code = f"from pathlib import Path;Path({str(marker)!r}).touch()"
            config = {'mode': 'idle', 'yellow': [sys.executable, '-c', code],
                      'command_port': command, 'camera_port': camera, 'supervisor_port': supervisor,
                      'startup_timeout_wall_s': 5}
            result = self.run_config(config, Path(tmp) / 'config.json')
            thread.join(timeout=10)
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse(marker.exists())

    def test_two_controllers_observed_through_full_match(self):
        from sensor_foundations.match_recording import MatchReplaySource, validate_match_recording
        command, camera, supervisor = allocate()
        code = ("import os,time;from sensor_foundations.simulation import SimulationConnection;"
                "c=SimulationConnection(port=int(os.environ['MATRIX_COMMAND_PORT']));c.start();"
                "s=c.request('status');"
                "exec(\"while not s['ended']:\\n if s['started']:\\n  c.request('drive',forward=.1,right=0,turn=0)\\n time.sleep(.1)\\n s=c.request('status')\");c.close()")
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'observations'
            config = {'mode': 'dual', 'yellow': [sys.executable, '-c', code], 'blue': [sys.executable, '-c', code],
                      'fixed_fps': 120, 'command_port': command, 'camera_port': camera, 'supervisor_port': supervisor,
                      'startup_timeout_wall_s': 10, 'match_timeout_wall_s': int(os.environ.get('MATCH_WALL_TIMEOUT', '240')), 'observation_path': str(path)}
            lossless = os.environ.get('LOSSLESS_NONVISUAL') == '1'
            if lossless:
                sensor_config = json.loads(Path('sensor_config.json').read_text())
                for camera_settings in sensor_config['simulation']['cameras'].values():
                    camera_settings['enabled'] = False
                if os.environ.get('LOSSLESS_LATENCY') == '1':
                    sensor_config['simulation']['dynamics_overrides'] = {'imu': {'latency_s': .9}, 'encoder': {'latency_s': .8}}
                    sensor_config['simulation']['lidar']['overrides']['latency_s'] = .7
                    sensor_config['simulation']['blue_dynamics_overrides'] = {'imu': {'latency_s': .6}, 'encoder': {'latency_s': .5}}
                    sensor_config['simulation']['blue_lidar'] = {'overrides': {'latency_s': .4}}
                sensor_path = Path(tmp) / 'sensors.json'
                sensor_path.write_text(json.dumps(sensor_config))
                config.update(lossless_nonvisual=True, sensor_config=str(sensor_path))
            camera_lossless = os.environ.get('LOSSLESS_CAMERAS') == '1'
            if camera_lossless:
                sensor_config = json.loads(Path('tests/fixtures/lossless-cameras.json').read_text())
                for camera_settings in sensor_config['simulation']['cameras'].values():
                    camera_settings['hz'] = 2
                    if os.environ.get('CAMERA_RESOLUTION'):
                        camera_settings['resolution_px'] = [int(x) for x in os.environ['CAMERA_RESOLUTION'].split('x')]
                if os.environ.get('LOSSLESS_LATENCY') == '1':
                    sensor_config['simulation']['dynamics_overrides'] = {'imu': {'latency_s': .9}, 'encoder': {'latency_s': .8}}
                    sensor_config['simulation']['lidar']['overrides']['latency_s'] = .7
                    sensor_config['simulation']['blue_dynamics_overrides'] = {'imu': {'latency_s': .6}, 'encoder': {'latency_s': .5}}
                    sensor_config['simulation']['blue_lidar'] = {'overrides': {'latency_s': .4}}
                sensor_path = Path(tmp) / 'cameras.json'
                sensor_path.write_text(json.dumps(sensor_config))
                config.update(lossless_cameras=True, headless=False, sensor_config=str(sensor_path))
            config_path = Path(tmp) / 'config.json'
            config_path.write_text(json.dumps(config))
            started_wall = time.monotonic()
            result = subprocess.run([sys.executable, 'match_supervisor.py', str(config_path)], capture_output=True,
                                    text=True, timeout=int(os.environ.get('MATCH_WALL_TIMEOUT', '240')) + 30)
            capture_wall = time.monotonic() - started_wall
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            states = [json.loads(line) for line in result.stdout.splitlines() if line.startswith('{')]
            self.assertEqual((states[-1]['lifecycle'], states[-1]['time']), ('ended', 100.0))
            recorded = MatchReplaySource(path)
            events = list(recorded.events())
            commands = [event for event in events if event['kind'] == 'command' and event['value']['action'] == 'drive']
            self.assertEqual({event['owner'] for event in commands}, {'yellow', 'blue'})
            observations = list(recorded.observations())
            self.assertEqual({item.owner for item in observations}, {'yellow', 'blue', 'shared'} if camera_lossless else {'yellow', 'blue'})
            self.assertGreater(max(item.measurement.metadata.acquisition_time_s for item in observations), 99)
            if camera_lossless:
                self.assertEqual(validate_match_recording(path), [])
                if os.environ.get('LOSSLESS_LATENCY') == '1':
                    for owner in ('yellow', 'blue'):
                        for sensor, expected_count in [('imu', 10000), ('wheel_encoders', 10000), ('lidar', 1000)]:
                            samples = [item.measurement for item in observations if item.owner == owner and item.measurement.metadata.sensor_id == sensor]
                            self.assertEqual(len(samples), expected_count)
                            self.assertGreater(samples[-1].metadata.acquisition_time_s, 99.9)
                for owner, sensor in [('yellow', 'lateral'), ('yellow', 'robot'), ('blue', 'lateral'), ('blue', 'robot'), ('shared', 'central')]:
                    images = [item.measurement for item in observations if item.owner == owner and item.measurement.metadata.sensor_id == sensor]
                    self.assertEqual(len(images), 200)
                    if os.environ.get('CAMERA_RESOLUTION'):
                        self.assertTrue(all([image.width, image.height] == [int(x) for x in os.environ['CAMERA_RESOLUTION'].split('x')] for image in images))
                    self.assertTrue(all(image.image.startswith(b'\xff\xd8') and image.image.endswith(b'\xff\xd9') for image in images))
                    self.assertEqual([image.metadata.sequence for image in images], list(range(200)))
                output = os.environ.get('CAMERA_BENCHMARK_OUTPUT')
                if output:
                    import sqlite3
                    database = path / 'match.sqlite3'
                    with sqlite3.connect(database) as db:
                        camera_count, jpeg_bytes = db.execute('SELECT count(*),sum(length(image)) FROM measurements WHERE image IS NOT NULL').fetchone()
                    report = {'mode': 'graphical dual lossless', 'profile': 'five cameras, ' + os.environ.get('CAMERA_RESOLUTION', '64x64') + ', 2 Hz each',
                              'simulated_s': 100, 'wall_s': capture_wall, 'database_bytes': database.stat().st_size,
                              'camera_frames': camera_count, 'jpeg_bytes': jpeg_bytes,
                              'measurement_count': len(observations), 'validation_errors': [],
                              'limitations': ['single run', 'reduced camera resolution and rate',
                                              'CPU and peak memory not measured', 'sensor latency up to 0.9 s' if os.environ.get('LOSSLESS_LATENCY') == '1' else 'zero sensor delivery latency']}
                    Path(output).write_text(json.dumps(report, indent=2) + '\n')
            elif lossless:
                self.assertEqual(validate_match_recording(path), [])
                for owner in ('yellow', 'blue'):
                    own = [item for item in observations if item.owner == owner]
                    self.assertEqual(sum(item.measurement.metadata.sensor_id == 'imu' for item in own), 10000)
                    self.assertEqual(sum(item.measurement.metadata.sensor_id == 'wheel_encoders' for item in own), 10000)
                    self.assertEqual(sum(item.measurement.metadata.sensor_id == 'lidar' for item in own), 1000)
            else:
                self.assertIn('recording is incomplete', validate_match_recording(path))

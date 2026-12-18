"""Exercise the experimental dual-source recorder against headless Godot."""
import os
import sqlite3
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

from sensor_foundations.match_recording import MatchReplaySource, validate_match_recording
from sensor_foundations.simulation import SimulationConnection
from test_dual_lifecycle_integration import ports


@unittest.skipUnless(os.environ.get('RUN_GODOT_INTEGRATION') == '1', 'requires Godot and local TCP ports')
class MatchRecordingIntegrationTest(unittest.TestCase):
    def test_idle_dual_capture_and_owner_replay(self):
        command, stream = ports(1), ports(3)
        while {command, command + 1} & {stream, stream + 3}:
            command, stream = ports(1), ports(3)
        graphical = os.environ.get('MATCH_CAPTURE_GRAPHICAL') == '1'
        shared = os.environ.get('MATCH_CAPTURE_SHARED') == '1'
        temp_config = tempfile.TemporaryDirectory()
        self.addCleanup(temp_config.cleanup)
        config_args = []
        if shared:
            import json
            config = json.loads(Path('sensor_config.json').read_text())
            config['simulation']['central_camera_owner'] = 'both'
            config_path = Path(temp_config.name) / 'config.json'
            config_path.write_text(json.dumps(config))
            config_args = [f'--sensor-config={config_path}']
        use_auth = os.environ.get('MATCH_CAPTURE_AUTH') == '1'
        env = os.environ.copy()
        env.pop('MATRIX_ROBOT_TOKEN', None)
        if use_auth:
            env.update(MATRIX_YELLOW_TOKEN='y' * 64, MATRIX_BLUE_TOKEN='b' * 64)
        proc = subprocess.Popen(['godot', *([] if graphical else ['--headless']), '--path', '.', '--log-file', '/tmp/dual-record-integration.log',
                                 '--', '--sensor-foundations', '--dual-robot', '--clean',
                                 *(['--controller-auth'] if use_auth else []),
                                 f'--command-port={command}', f'--stream-port={stream}', *config_args],
                                env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: (proc.terminate(), proc.wait(timeout=10)) if proc.poll() is None else None)
        for _ in range(100):
            try:
                probe = SimulationConnection(port=command, timeout=1, token=env.get('MATRIX_YELLOW_TOKEN', ''))
                probe.close()
                break
            except OSError:
                if proc.poll() is not None:
                    self.fail('simulator exited before listening')
                time.sleep(.05)
        else:
            self.fail('simulator did not listen')
        time.sleep(.1)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'capture'
            result = subprocess.run([os.environ.get('TEST_PYTHON', 'python3'), 'sensor_match_session.py',
                                     'capture', str(path), '--command-port', str(command),
                                     '--camera-port', str(stream), '--seconds', '2', '--wall-timeout', '20'],
                                    capture_output=True, text=True, timeout=30, env=env)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn('"status": "incomplete"', result.stdout)
            self.assertIn('recording is incomplete', validate_match_recording(path))
            for owner in ('yellow', 'blue'):
                observations = list(MatchReplaySource(path, owners=[owner]).observations())
                self.assertEqual({item.owner for item in observations}, {owner})
                self.assertTrue({'imu', 'wheel_encoders', 'lidar'} <=
                                {item.measurement.metadata.sensor_id for item in observations})
                self.assertTrue(all(item.match_session_id for item in observations))
                if graphical:
                    self.assertTrue({'lateral', 'robot'} <=
                                    {item.measurement.metadata.sensor_id for item in observations})
            with sqlite3.connect(path / 'match.sqlite3') as db:
                self.assertGreater(db.execute("SELECT count(*) FROM events WHERE kind='actuator'").fetchone()[0], 0)
                if graphical and shared:
                    self.assertGreater(db.execute("SELECT count(*) FROM measurements WHERE owner='shared' AND sensor='central'").fetchone()[0], 0)
                    self.assertEqual(db.execute("SELECT count(*) FROM measurements WHERE owner != 'shared' AND sensor='central'").fetchone()[0], 0)

    def test_simulator_crash_leaves_recoverable_incomplete_capture(self):
        command, stream = ports(1), ports(3)
        while {command, command + 1} & {stream, stream + 3}:
            command, stream = ports(1), ports(3)
        proc = subprocess.Popen(['godot', '--headless', '--path', '.', '--log-file', '/tmp/dual-record-crash.log',
                                 '--', '--sensor-foundations', '--dual-robot', '--clean',
                                 f'--command-port={command}', f'--stream-port={stream}'],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: (proc.terminate(), proc.wait(timeout=10)) if proc.poll() is None else None)
        for _ in range(100):
            try:
                probe = SimulationConnection(port=command, timeout=1)
                probe.close()
                break
            except OSError:
                if proc.poll() is not None:
                    self.fail('simulator exited before listening')
                time.sleep(.05)
        else:
            self.fail('simulator did not listen')
        time.sleep(.1)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'capture'
            capture = subprocess.Popen([os.environ.get('TEST_PYTHON', 'python3'), 'sensor_match_session.py',
                                        'capture', str(path), '--command-port', str(command),
                                        '--camera-port', str(stream), '--seconds', '100', '--wall-timeout', '20'],
                                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            try:
                deadline = time.monotonic() + 10
                while time.monotonic() < deadline:
                    try:
                        with sqlite3.connect(f'file:{(path / "match.sqlite3").resolve()}?mode=ro', uri=True) as db:
                            if db.execute('SELECT count(*) FROM measurements').fetchone()[0] > 0:
                                break
                    except sqlite3.Error:
                        pass
                    if capture.poll() is not None:
                        self.fail('capture exited before first measurement')
                    time.sleep(.05)
                else:
                    self.fail('capture did not produce measurements')
                proc.kill()
                proc.wait(timeout=10)
                stdout, stderr = capture.communicate(timeout=20)
                self.assertNotEqual(capture.returncode, 0, stdout + stderr)
                self.assertIn('recording is incomplete', validate_match_recording(path))
                self.assertGreater(len(list(MatchReplaySource(path, owners=['yellow']).observations())), 0)
            finally:
                if capture.poll() is None:
                    capture.kill()
                    capture.wait()

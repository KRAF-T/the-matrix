"""Team capabilities gate command and camera endpoints in dual mode."""
import json
import os
import socket
import tempfile
from pathlib import Path
import subprocess
import time
import unittest
from camera_stream import frames
from sensor_foundations.simulation import SimulationConnection
from test_dual_lifecycle_integration import ports


@unittest.skipUnless(os.environ.get('RUN_GODOT_INTEGRATION') == '1', 'requires Godot and local TCP ports')
class ControllerAuthTest(unittest.TestCase):
    def test_command_and_camera_capabilities(self):
        command, stream = ports(1), ports(3)
        while {command, command + 1} & {stream, stream + 3}:
            command, stream = ports(1), ports(3)
        yellow_token, blue_token = 'y' * 64, 'b' * 64
        env = os.environ.copy()
        env.update(MATRIX_YELLOW_TOKEN=yellow_token, MATRIX_BLUE_TOKEN=blue_token)
        env.pop('MATRIX_ROBOT_TOKEN', None)
        graphical = os.environ.get('AUTH_GRAPHICAL') == '1'
        sharing = os.environ.get('AUTH_SHARED') == '1'
        config_args = []
        if sharing:
            tmp = tempfile.TemporaryDirectory()
            self.addCleanup(tmp.cleanup)
            config = json.loads(Path('sensor_config.json').read_text())
            config['simulation']['central_camera_owner'] = 'both'
            path = Path(tmp.name) / 'config.json'
            path.write_text(json.dumps(config))
            config_args = [f'--sensor-config={path}']
        proc = subprocess.Popen(['godot', *([] if graphical else ['--headless']), '--path', '.',
                                 '--log-file', '/tmp/dual-auth.log', '--', '--sensor-foundations',
                                 '--dual-robot', '--controller-auth', '--clean',
                                 f'--command-port={command}', f'--stream-port={stream}', *config_args],
                                env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: (proc.terminate(), proc.wait(timeout=10)) if proc.poll() is None else None)
        for _ in range(100):
            try:
                sock = socket.create_connection(('127.0.0.1', command), timeout=1)
                break
            except OSError:
                if proc.poll() is not None:
                    self.fail('simulator failed to start')
                time.sleep(.05)
        else:
            self.fail('simulator did not listen')
        with sock, sock.makefile('rb') as raw:
            sock.sendall(b'{"action":"status"}\n')
            response = json.loads(raw.readline())
            self.assertFalse(response['ok'])
            self.assertNotIn('gripper', response)
            self.assertNotIn('time', response)
        time.sleep(.1)
        # A rejected authentication followed by a pipelined status must never
        # leak robot state from the buffered second line.
        with socket.create_connection(('127.0.0.1', command + 1), timeout=2) as raw:
            raw.settimeout(3)
            with raw.makefile('rb') as reply:
                request = json.dumps({'action': 'authenticate', 'token': yellow_token}).encode() + b'\n'
                raw.sendall(request + b'{"action":"status"}\n')
                self.assertFalse(json.loads(reply.readline())['ok'])
                self.assertEqual(reply.readline(), b'')
        time.sleep(.1)
        with self.assertRaises(RuntimeError):
            SimulationConnection(port=command + 1, timeout=2, token=yellow_token)
        time.sleep(.1)
        yellow = SimulationConnection(port=command, timeout=2, token=yellow_token)
        self.addCleanup(yellow.close)
        blue = SimulationConnection(port=command + 1, timeout=2, token=blue_token)
        self.addCleanup(blue.close)
        yellow.start()
        blue.start()
        self.assertTrue(yellow.request('status')['started'])
        self.assertEqual(blue.calibrations()[0], yellow.calibrations()[0] + '-blue')
        with socket.create_connection(('127.0.0.1', stream + 3), timeout=2) as raw:
            raw.settimeout(.3)
            with self.assertRaises(socket.timeout):
                raw.recv(4)
            raw.sendall(json.dumps({'action': 'authenticate', 'token': yellow_token}).encode() + b'\n')
            raw.settimeout(3)
            self.assertEqual(raw.recv(4), b'')
        if graphical:
            time.sleep(.2)
            source = frames(stream + 3, timeout=8, token=blue_token)
            try:
                frame = next(frame for frame in source if not sharing or 'central' in frame.jpeg)
                self.assertTrue(frame.jpeg)
                for name, info in frame.camera_metadata.items():
                    self.assertEqual(info['owner_id'], 'shared' if name == 'central' and sharing else 'blue')
            finally:
                source.close()

"""Exercise backpressure and recorder disconnect in the nonvisual profile."""
import json
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import time
import unittest
from sensor_foundations.simulation import SimulationConnection
from test_dual_lifecycle_integration import ports


def allocate():
    command, camera, supervisor = ports(1), ports(3), ports(1)
    while len({command, command + 1, camera, camera + 3, supervisor}) != 5:
        command, camera, supervisor = ports(1), ports(3), ports(1)
    return command, camera, supervisor


@unittest.skipUnless(os.environ.get('RUN_GODOT_INTEGRATION') == '1', 'requires Godot and local TCP ports')
class LosslessObserverTest(unittest.TestCase):
    def launch(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        config = json.loads(Path('sensor_config.json').read_text())
        for camera in config['simulation']['cameras'].values():
            camera['enabled'] = False
        path = Path(tmp.name) / 'sensors.json'
        path.write_text(json.dumps(config))
        command, camera, supervisor = allocate()
        proc = subprocess.Popen(['godot', '--headless', '--fixed-fps', '120', '--path', '.',
                                 '--log-file', str(Path(tmp.name) / 'godot.log'), '--',
                                 '--sensor-foundations', '--dual-robot', '--lossless-observe', '--clean',
                                 f'--command-port={command}', f'--stream-port={camera}',
                                 f'--supervisor-port={supervisor}', '--supervisor-nonce=observer-test',
                                 f'--sensor-config={path}'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: (proc.terminate(), proc.wait(timeout=10)) if proc.poll() is None else None)
        for _ in range(150):
            try:
                sock = socket.create_connection(('127.0.0.1', supervisor), timeout=1)
                break
            except OSError:
                if proc.poll() is not None:
                    self.fail('simulator failed to start')
                time.sleep(.05)
        else:
            self.fail('supervisor endpoint unavailable')
        sock.settimeout(5)
        stream = sock.makefile('rb')
        def request(action):
            sock.sendall((json.dumps({'action': action, 'nonce': 'observer-test'}) + '\n').encode())
            return json.loads(stream.readline(16_000_001))
        self.assertTrue(request('observation_info')['ok'])
        yellow = SimulationConnection(port=command, timeout=3, token='')
        blue = SimulationConnection(port=command + 1, timeout=3, token='')
        self.addCleanup(yellow.close)
        self.addCleanup(blue.close)
        yellow.start()
        blue.start()
        return sock, stream, request, yellow, blue

    def test_slow_consumer_pauses_then_resumes_without_dropping(self):
        sock, stream, request, yellow, _ = self.launch()
        try:
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                status = yellow.request('status')
                if status['observation_paused']:
                    break
                time.sleep(.05)
            self.assertTrue(status['observation_paused'])
            stopped_at = status['time']
            time.sleep(.2)
            self.assertEqual(yellow.request('status')['time'], stopped_at)
            total = 0
            while True:
                batch = request('observations')
                self.assertEqual(batch['drops'], 0)
                total += len(batch['items'])
                if batch['remaining'] == 0:
                    break
            self.assertGreaterEqual(total, 896)
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                status = yellow.request('status')
                if status['time'] > stopped_at:
                    break
                time.sleep(.05)
            self.assertGreater(status['time'], stopped_at)
        finally:
            stream.close()
            sock.close()

    def test_recorder_disconnect_stops_both_controllers(self):
        sock, stream, _, yellow, blue = self.launch()
        yellow.request('drive', forward=.5, right=0, turn=0)
        blue.request('drive', forward=.5, right=0, turn=0)
        stream.close()
        sock.close()
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            status = yellow.request('status')
            if status['ended']:
                break
            time.sleep(.05)
        self.assertEqual(status['end_reason'], 'observer_failure')
        self.assertEqual(status['observation_error'], 'observer disconnected')
        with self.assertRaises(RuntimeError):
            blue.request('drive', forward=.5, right=0, turn=0)

    def test_rejects_camera_or_latency_before_starting_match(self):
        for invalid in ('camera', 'latency'):
            with self.subTest(invalid=invalid), tempfile.TemporaryDirectory() as tmp:
                config = json.loads(Path('sensor_config.json').read_text())
                for camera in config['simulation']['cameras'].values():
                    camera['enabled'] = False
                if invalid == 'camera':
                    config['simulation']['cameras']['robot']['enabled'] = True
                else:
                    config['simulation']['dynamics_overrides'] = {'imu': {'latency_s': 1.1}}
                path = Path(tmp) / 'sensors.json'
                path.write_text(json.dumps(config))
                command, camera, supervisor = allocate()
                proc = subprocess.run(['godot', '--headless', '--path', '.', '--log-file', str(Path(tmp) / 'godot.log'),
                                       '--', '--sensor-foundations', '--dual-robot', '--lossless-observe', '--clean',
                                       f'--command-port={command}', f'--stream-port={camera}',
                                       f'--supervisor-port={supervisor}', '--supervisor-nonce=observer-test',
                                       f'--sensor-config={path}'], capture_output=True, text=True, timeout=15)
                self.assertNotEqual(proc.returncode, 0, proc.stdout + proc.stderr)
                self.assertIn('requires all cameras disabled' if invalid == 'camera' else 'requires sensor latency between 0 and 1 second',
                              proc.stdout + proc.stderr)

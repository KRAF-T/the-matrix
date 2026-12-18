"""Graphical recording observer remains independent of camera viewers."""
import json
import os
import socket
import subprocess
import threading
import time
import unittest
from camera_stream import frames
from sensor_foundations.simulation import SimulationConnection
from test_dual_lifecycle_integration import ports


def allocate():
    command, camera, supervisor = ports(1), ports(3), ports(1)
    while len({command, command + 1, camera, camera + 3, supervisor}) != 5:
        command, camera, supervisor = ports(1), ports(3), ports(1)
    return command, camera, supervisor


@unittest.skipUnless(os.environ.get('RUN_CAMERA_GRAPHICAL') == '1', 'requires graphical Godot and local ports')
class CameraRecordingTest(unittest.TestCase):
    def test_viewer_disconnect_does_not_interrupt_recording(self):
        command, camera, supervisor = allocate()
        proc = subprocess.Popen(['godot', '--path', '.', '--log-file', '/tmp/lossless-camera-viewer.log',
                                 '--', '--sensor-foundations', '--dual-robot', '--lossless-cameras', '--clean',
                                 '--sensor-config=res://tests/fixtures/lossless-cameras.json',
                                 f'--command-port={command}', f'--stream-port={camera}',
                                 f'--supervisor-port={supervisor}', '--supervisor-nonce=camera-test'],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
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
        sock.settimeout(10)
        stream = sock.makefile('rb')
        def request(action):
            sock.sendall((json.dumps({'action': action, 'nonce': 'camera-test'}) + '\n').encode())
            return json.loads(stream.readline(16_000_001))
        self.assertTrue(request('observation_info')['ok'])
        yellow = SimulationConnection(port=command, timeout=3, token='')
        blue = SimulationConnection(port=command + 1, timeout=3, token='')
        self.addCleanup(yellow.close)
        self.addCleanup(blue.close)
        stop = threading.Event()
        errors, sequences = [], {}
        def drain():
            try:
                while not stop.is_set():
                    batch = request('observations')
                    if not batch['ok'] or batch.get('observation_error') or batch['drops']:
                        raise RuntimeError(str(batch))
                    for item in batch['items']:
                        if item['kind'] == 'measurement' and item['value'].get('camera_id'):
                            key = (item['owner'], item['value']['camera_id'])
                            sequences[key] = item['value']['metadata']['sequence']
                    time.sleep(.01)
            except Exception as exc:
                errors.append(str(exc))
        worker = threading.Thread(target=drain, daemon=True)
        worker.start()
        source = None
        try:
            yellow.start()
            blue.start()
            source = frames(camera + 3, timeout=10)
            frame = next(frame for frame in source if 'robot' in frame.jpeg)
            before = frame.camera_sequences['robot']
            source.close()
            source = None
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline and sequences.get(('blue', 'robot'), -1) <= before:
                if errors:
                    self.fail(errors[0])
                time.sleep(.05)
            self.assertGreater(sequences.get(('blue', 'robot'), -1), before)
            self.assertEqual(yellow.request('status')['observation_error'], '')
            self.assertFalse(errors)
        finally:
            if source is not None:
                source.close()
            stop.set()
            worker.join(timeout=10)
            stream.close()
            sock.close()
        self.assertFalse(worker.is_alive())
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            status = yellow.request('status')
            if status['end_reason'] == 'observer_failure':
                break
            time.sleep(.05)
        self.assertEqual(status['end_reason'], 'observer_failure')
        self.assertEqual(status['observation_error'], 'observer disconnected')

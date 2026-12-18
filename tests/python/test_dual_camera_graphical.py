"""Opt-in real-render test of camera ownership and calibration IDs."""
from concurrent.futures import ThreadPoolExecutor
import os
import json
from pathlib import Path
import tempfile
import subprocess
import time
import unittest
from camera_stream import frames
from sensor_foundations.simulation import SimulationConnection
from test_dual_lifecycle_integration import ports


def collect(port, session, calibrations, expected, match_id, owner):
    seen = set()
    source = frames(port, timeout=15)
    try:
        for frame in source:
            if frame.session_id != session:
                raise AssertionError('camera session mismatch')
            for name, jpeg in frame.jpeg.items():
                if name not in calibrations or frame.calibration_ids[name] != calibrations[name].calibration_id:
                    raise AssertionError('unowned camera or wrong calibration')
                if (frame.camera_metadata[name].get('match_session_id'), frame.camera_metadata[name].get('owner_id')) != (match_id, owner):
                    raise AssertionError('camera identity mismatch')
                if (frame.camera_metadata[name]['width'], frame.camera_metadata[name]['height']) != (calibrations[name].width, calibrations[name].height):
                    raise AssertionError('camera dimensions do not match calibration')
                if not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
                    raise AssertionError('invalid JPEG framing')
                seen.add(name)
            if seen == expected:
                return seen
    finally:
        source.close()
    raise AssertionError('stream closed before both cameras delivered')


@unittest.skipUnless(os.environ.get('RUN_CAMERA_GRAPHICAL') == '1', 'requires graphical Godot and local TCP ports')
class DualCameraTest(unittest.TestCase):
    def test_robot_and_lateral_streams(self):
        command, stream = ports(1), ports(3)
        while {command, command + 1} & {stream, stream + 3}:
            command, stream = ports(1), ports(3)
        owner = os.environ.get('DUAL_CENTRAL_OWNER', 'none')
        config_path = None
        if owner != 'none':
            directory = tempfile.TemporaryDirectory()
            self.addCleanup(directory.cleanup)
            config = json.loads(Path('sensor_config.json').read_text())
            config['simulation']['central_camera_owner'] = owner
            config_path = str(Path(directory.name) / 'camera.json')
            Path(config_path).write_text(json.dumps(config))
        elif os.environ.get('DUAL_CAMERA_HAWKEYE') == '1':
            config_path = 'res://tests/fixtures/dual-dynamics.json'
        proc = subprocess.Popen(['godot', '--path', '.', '--log-file', '/tmp/dual-camera-graphical.log',
                                 '--', '--sensor-foundations', '--dual-robot', '--clean',
                                 f'--command-port={command}', f'--stream-port={stream}',
                                 *([f'--sensor-config={config_path}'] if config_path else [])],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: (proc.terminate(), proc.wait(timeout=10)) if proc.poll() is None else None)
        for _ in range(150):
            try:
                yellow = SimulationConnection(port=command, timeout=3)
                break
            except OSError:
                if proc.poll() is not None:
                    self.fail('graphical simulator exited before listening')
                time.sleep(.1)
        else:
            self.fail('graphical simulator did not listen')
        self.addCleanup(yellow.close)
        blue = SimulationConnection(port=command + 1, timeout=3)
        self.addCleanup(blue.close)
        ys, yc = yellow.calibrations()
        bs, bc = blue.calibrations()
        self.assertNotEqual(ys, bs)
        if os.environ.get('DUAL_CAMERA_HAWKEYE') == '1':
            self.assertEqual((bc['lateral'].width, bc['lateral'].height), (4624, 3472))
        expected_yellow = {'robot', 'lateral'} | ({'central'} if owner == 'yellow' else set())
        expected_blue = {'robot', 'lateral'} | ({'central'} if owner == 'blue' else set())
        self.assertEqual(set(yc), expected_yellow)
        self.assertEqual(set(bc), expected_blue)
        with ThreadPoolExecutor(max_workers=2) as pool:
            yf = pool.submit(collect, stream, ys, yc, expected_yellow, yellow.match_session_id, 'yellow')
            bf = pool.submit(collect, stream + 3, bs, bc, expected_blue, blue.match_session_id, 'blue')
            yellow.start()
            blue.start()
            self.assertEqual(yf.result(timeout=25), expected_yellow)
            self.assertEqual(bf.result(timeout=25), expected_blue)

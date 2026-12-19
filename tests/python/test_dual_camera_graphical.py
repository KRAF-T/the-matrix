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
    central = {}
    source = frames(port, timeout=15)
    try:
        for frame in source:
            if frame.session_id != session:
                raise AssertionError('camera session mismatch')
            for name, jpeg in frame.jpeg.items():
                if name not in calibrations or frame.calibration_ids[name] != calibrations[name].calibration_id:
                    raise AssertionError('unowned camera or wrong calibration')
                if (frame.camera_metadata[name].get('match_session_id'), frame.camera_metadata[name].get('owner_id')) != (match_id, 'shared' if name == 'central' and expected == {'robot', 'lateral', 'central'} and os.environ.get('DUAL_CENTRAL_OWNER') == 'both' else owner):
                    raise AssertionError('camera identity mismatch')
                if (frame.camera_metadata[name]['width'], frame.camera_metadata[name]['height']) != (calibrations[name].width, calibrations[name].height):
                    raise AssertionError('camera dimensions do not match calibration')
                if not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
                    raise AssertionError('invalid JPEG framing')
                seen.add(name)
                if name == 'central':
                    central[frame.camera_sequences[name]] = (jpeg, frame.time_s)
            if seen == expected and (os.environ.get('DUAL_CENTRAL_OWNER') != 'both' or len(central) >= 3):
                return seen, central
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
        expected_yellow = {'robot', 'lateral'} | ({'central'} if owner in ('yellow', 'both', 'per_team') else set())
        expected_blue = {'robot', 'lateral'} | ({'central'} if owner in ('blue', 'both', 'per_team') else set())
        self.assertEqual(set(yc), expected_yellow)
        self.assertEqual(set(bc), expected_blue)
        with ThreadPoolExecutor(max_workers=2) as pool:
            yf = pool.submit(collect, stream, ys, yc, expected_yellow, yellow.match_session_id, 'yellow')
            bf = pool.submit(collect, stream + 3, bs, bc, expected_blue, blue.match_session_id, 'blue')
            yellow.start()
            blue.start()
            yseen, ycentral = yf.result(timeout=25)
            bseen, bcentral = bf.result(timeout=25)
            self.assertEqual(yseen, expected_yellow)
            self.assertEqual(bseen, expected_blue)
            if owner == 'both':
                common = ycentral.keys() & bcentral.keys()
                self.assertTrue(common, 'no shared acquisition observed by both teams')
                for sequence in common:
                    self.assertEqual(ycentral[sequence], bcentral[sequence])

    def test_shared_camera_subscriber_disconnect_and_reconnect(self):
        command, stream = ports(1), ports(3)
        while {command, command + 1} & {stream, stream + 3}:
            command, stream = ports(1), ports(3)
        with tempfile.TemporaryDirectory() as tmp:
            config = json.loads(Path('sensor_config.json').read_text())
            config['simulation']['central_camera_owner'] = 'both'
            path = Path(tmp) / 'config.json'
            path.write_text(json.dumps(config))
            proc = subprocess.Popen(['godot', '--path', '.', '--log-file', '/tmp/dual-camera-reconnect.log',
                                     '--', '--sensor-foundations', '--dual-robot', '--clean',
                                     f'--command-port={command}', f'--stream-port={stream}', f'--sensor-config={path}'],
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.addCleanup(lambda: (proc.terminate(), proc.wait(timeout=10)) if proc.poll() is None else None)
            for _ in range(150):
                try:
                    yellow = SimulationConnection(port=command, timeout=3)
                    break
                except OSError:
                    if proc.poll() is not None:
                        self.fail('simulator failed to start')
                    time.sleep(.1)
            else:
                self.fail('simulator did not listen')
            self.addCleanup(yellow.close)
            blue = SimulationConnection(port=command + 1, timeout=3)
            self.addCleanup(blue.close)
            yellow.start()
            blue.start()
            yframes = frames(stream, timeout=10)
            bframes = frames(stream + 3, timeout=10)
            try:
                next(bframes)
                bframes.close()
                first = next(frame for frame in yframes if 'central' in frame.jpeg)
                time.sleep(.2)
                second = next(frame for frame in yframes if 'central' in frame.jpeg and frame.camera_sequences['central'] > first.camera_sequences['central'])
                self.assertGreater(second.camera_sequences['central'], first.camera_sequences['central'])
                bframes = frames(stream + 3, timeout=10)
                reopened = next(frame for frame in bframes if 'central' in frame.jpeg)
                self.assertEqual(reopened.camera_metadata['central']['owner_id'], 'shared')
                self.assertTrue(blue.request('status')['started'])
            finally:
                yframes.close()
                bframes.close()

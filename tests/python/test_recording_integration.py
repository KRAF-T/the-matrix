"""Opt-in end-to-end barrier tests using isolated headless simulator ports."""
import argparse
import contextlib
import io
import json
import os
import subprocess
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from sensor_foundations.recording import inspect_session, validate_session
from sensor_foundations.simulation import SimulationConnection
from sensor_session import record


@unittest.skipUnless(os.environ.get('RUN_RECORDING_INTEGRATION') == '1', 'requires Godot and local TCP ports')
class BarrierIntegration(unittest.TestCase):
    def run_session(self, slow, latency=False):
        with tempfile.TemporaryDirectory() as tmp:
            config = json.loads(Path('sensor_config.json').read_text())
            for camera in config['simulation']['cameras'].values():
                camera['enabled'] = False
            config['simulation']['lidar_enabled'] = latency
            config['simulation']['imu_enabled'] = latency
            if latency:
                config['simulation']['lidar']['overrides']['latency_s'] = 0.3
                config['simulation']['dynamics_overrides'] = {'encoder': {'latency_s': 0.3}, 'imu': {'latency_s': 0.3}}
            config_path = Path(tmp) / 'config.json'
            config_path.write_text(json.dumps(config))
            session = Path(tmp) / 'session'
            process = subprocess.Popen(['godot', '--headless', '--path', '.', '--log-file', str(Path(tmp) / 'godot.log'),
                '--', '--sensor-foundations', '--clean', '--stream-port=18975', '--command-port=18976',
                '--sensor-config=' + str(config_path)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                for _ in range(100):
                    try:
                        conn = SimulationConnection(port=18976, timeout=.2)
                        conn.close()
                        break
                    except OSError:
                        if process.poll() is not None:
                            self.fail('Godot exited before listening')
                        time.sleep(.05)
                else:
                    self.fail('Godot did not listen')
                args = argparse.Namespace(config=str(config_path), host='127.0.0.1', command_port=18976,
                    camera_port=18975, session=str(session), seconds=6 if slow else 1,
                    drain_timeout=2, forward=None, ground_truth=False)
                original = SimulationConnection.start
                def slow_start(connection):
                    original(connection)
                    time.sleep(8)
                with contextlib.redirect_stdout(io.StringIO()), patch.object(SimulationConnection, 'start', slow_start if slow else original):
                    result = record(args)
                info = inspect_session(session)
                if slow:
                    self.assertEqual(result, 1)
                    self.assertEqual(info['status'], 'incomplete')
                    self.assertGreater(info['loss_accounting']['count_difference']['wheel_encoders'], 0)
                    self.assertTrue(validate_session(session))
                else:
                    self.assertEqual(result, 0)
                    self.assertEqual(info['status'], 'complete')
                    self.assertEqual(set(info['sensors']), {'wheel_encoders', 'imu', 'lidar'} if latency else {'wheel_encoders'})
                    if latency:
                        self.assertGreater(info['sensors']['lidar']['count'], 0)
                        self.assertEqual(info['completion_barrier']['expected']['lidar'], info['sensors']['lidar']['count'])
                    self.assertEqual(validate_session(session), [])
            finally:
                process.terminate()
                process.wait(timeout=10)

    def test_disabled_streams_complete(self):
        self.run_session(False)

    def test_slow_consumer_is_incomplete(self):
        self.run_session(True)

    def test_progressive_lidar_and_latency_drain(self):
        self.run_session(False, latency=True)

@unittest.skipUnless(os.environ.get('RUN_RECORDING_GRAPHICAL') == '1', 'requires graphical Godot and local TCP ports')
class CameraBackpressureIntegration(unittest.TestCase):
    def test_16mp_and_other_cameras_are_contiguous(self):
        with tempfile.TemporaryDirectory() as tmp:
            config = json.loads(Path('sensor_config.json').read_text())
            config['simulation']['cameras']['central'] = {'enabled': True, 'profile': 'hawkeye_reference'}
            config_path = Path(tmp) / 'config.json'
            config_path.write_text(json.dumps(config))
            session = Path(tmp) / 'session'
            process = subprocess.Popen(['godot', '--path', '.', '--log-file', str(Path(tmp) / 'godot.log'),
                '--', '--sensor-foundations', '--clean', '--stream-port=18985', '--command-port=18986',
                '--sensor-config=' + str(config_path)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                for _ in range(200):
                    try:
                        conn = SimulationConnection(port=18986, timeout=.2)
                        conn.close()
                        break
                    except OSError:
                        if process.poll() is not None:
                            self.fail('Godot exited before listening')
                        time.sleep(.05)
                else:
                    self.fail('Godot did not listen')
                args = argparse.Namespace(config=str(config_path), host='127.0.0.1', command_port=18986,
                    camera_port=18985, session=str(session), seconds=3, drain_timeout=10,
                    forward=None, ground_truth=False)
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(record(args), 0)
                info = inspect_session(session)
                self.assertEqual(info['status'], 'complete')
                self.assertEqual(set(info['sensors']), {'central', 'lateral', 'robot', 'imu', 'wheel_encoders', 'lidar'})
                self.assertEqual(info['loss_accounting']['receiver_dropped_packets'], 0)
                self.assertEqual(validate_session(session), [])
            finally:
                process.terminate()
                process.wait(timeout=10)

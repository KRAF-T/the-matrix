"""Exercise the two command sockets against a real Godot process."""
import os
import socket
import subprocess
import time
import unittest

from sensor_foundations.contracts import RobotCommand
from sensor_foundations.simulation import SimulationConnection


def ports(offset):
    for _ in range(100):
        with socket.socket() as a:
            a.bind(('127.0.0.1', 0))
            port = a.getsockname()[1]
            if port + offset > 65535:
                continue
            try:
                with socket.socket() as b:
                    b.bind(('127.0.0.1', port + offset))
                    return port
            except OSError:
                continue
    raise RuntimeError('no port pair')


@unittest.skipUnless(os.environ.get('RUN_GODOT_INTEGRATION') == '1', 'requires Godot and local TCP ports')
class DualLifecycleTest(unittest.TestCase):
    def test_barrier_disconnect_and_permissions(self):
        command, stream = ports(1), ports(3)
        while {command, command + 1} & {stream, stream + 3}:
            command, stream = ports(1), ports(3)
        proc = subprocess.Popen(['godot', '--headless', '--path', '.', '--log-file', '/tmp/dual-lifecycle.log',
                                 '--', '--sensor-foundations', '--dual-robot', '--evaluation',
                                 '--sensor-config=res://tests/fixtures/dual-lidar.json',
                                 f'--command-port={command}', f'--stream-port={stream}'],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: (proc.terminate(), proc.wait(timeout=10)) if proc.poll() is None else None)
        for _ in range(100):
            try:
                yellow = SimulationConnection(port=command, timeout=2)
                break
            except OSError:
                if proc.poll() is not None:
                    self.fail('simulator exited before listening')
                time.sleep(.05)
        else:
            self.fail('simulator did not listen')
        self.addCleanup(yellow.close)
        blue = SimulationConnection(port=command + 1, timeout=2)
        self.addCleanup(blue.close)
        self.assertEqual(set(yellow.calibrations()[1]), {'robot', 'lateral'})
        self.assertEqual(set(blue.calibrations()[1]), {'robot', 'lateral'})
        self.assertEqual(yellow.lidar_hz, 10)
        self.assertEqual(blue.lidar_hz, 5)
        self.assertEqual(yellow.match_session_id, blue.match_session_id)
        self.assertTrue(yellow.match_session_id)
        self.assertEqual((yellow.owner_id, blue.owner_id), ('yellow', 'blue'))
        self.assertEqual(blue.configuration['simulation']['lidar']['distance_noise_m'], .04)
        # Debug channels: the ground-truth evaluation probe is dev tooling, enabled only by the `--evaluation`
        # flag (never passed by the match supervisor), and then readable on the yellow connection only
        # (docs/dual-team-sensor-symmetry.md). The blue connection never gets any of them.
        evaluation = yellow.request('evaluation')['evaluation']
        self.assertIn('robot_position_godot_m', evaluation)
        for action in ('camera_truth', 'recording_mode', 'recording_barrier'):
            with self.assertRaises(RuntimeError):
                yellow.request(action)
        for action in ('evaluation', 'camera_truth', 'recording_mode', 'recording_barrier'):
            with self.assertRaises(RuntimeError):
                blue.request(action)
        yellow.start()
        self.assertTrue(yellow.request('status')['ready'])
        self.assertFalse(yellow.request('status')['started'])
        time.sleep(.1)
        self.assertEqual(yellow.request('status')['time'], 0)
        # A ready controller that disconnects must re-register before start.
        yellow.close()
        time.sleep(.1)
        yellow = SimulationConnection(port=command, timeout=2)
        self.addCleanup(yellow.close)
        blue.start()
        self.assertFalse(blue.request('status')['started'])
        yellow.start()
        self.assertTrue(yellow.request('status')['started'])
        self.assertTrue(blue.request('status')['started'])
        yellow.send(RobotCommand(forward=.5))
        blue.send(RobotCommand(forward=.5))
        yellow.request('stop')
        time.sleep(.15)
        self.assertGreater(blue.request('status')['time'], 0)
        samples = blue.encoder_samples()
        self.assertTrue(any(any(t != 0 for t in sample.cumulative_ticks) for sample in samples))
        previous = samples[-1].cumulative_ticks
        yellow.close()
        blue.send(RobotCommand(forward=.5))
        time.sleep(.15)
        self.assertTrue(blue.request('status')['started'])
        self.assertNotEqual(blue.encoder_samples()[-1].cumulative_ticks, previous)

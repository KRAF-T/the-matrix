"""Run two independent starter processes against the same Godot match.

The starter (examples/match_starter) exercises every sensor and actuator of the public SDK and exits 1 if any
check fails. Headless Godot renders no camera image, so two variants exist:

* headless (``RUN_GODOT_INTEGRATION=1``): every non-camera check must pass and the camera checks must be the
  only failures, reported as "no sample received";
* graphical (``RUN_GODOT_INTEGRATION=1 RUN_CAMERA_GRAPHICAL=1``, needs a display): every check must pass.
"""
import os
import re
import subprocess
import time
import unittest
from test_dual_lifecycle_integration import ports
from sensor_foundations.simulation import SimulationConnection

CAMERA_CHECKS = {'sensor robot', 'sensor lateral'}
SUMMARY = re.compile(r"summary: (\d+) passed, (\d+) failed (\[.*\])")


@unittest.skipUnless(os.environ.get('RUN_GODOT_INTEGRATION') == '1', 'requires Godot and local TCP ports')
class StarterTest(unittest.TestCase):
    def run_starters(self, headless):
        command, stream = ports(1), ports(3)
        while {command, command + 1} & {stream, stream + 3}:
            command, stream = ports(1), ports(3)
        godot = subprocess.Popen(['godot'] + (['--headless'] if headless else []) + [
                                  '--path', '.', '--log-file', '/tmp/starter-integration.log',
                                  '--', '--sensor-foundations', '--dual-robot', '--clean',
                                  f'--command-port={command}', f'--stream-port={stream}'],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: (godot.terminate(), godot.wait(timeout=10)) if godot.poll() is None else None)
        for _ in range(200):
            try:
                probe = SimulationConnection(port=command, timeout=1)
                probe.close()
                break
            except OSError:
                if godot.poll() is not None:
                    self.fail('simulator exited before listening')
                time.sleep(.05)
        else:
            self.fail('simulator did not listen')
        time.sleep(.1)
        controllers = []
        for team, cp, sp in [('yellow', command, stream), ('blue', command + 1, stream + 3)]:
            controllers.append((team, subprocess.Popen([os.environ.get('TEST_PYTHON', 'python3'), '-m',
                                                        'examples.match_starter.main', '--team', team,
                                                        '--command-port', str(cp), '--camera-port', str(sp)],
                                                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)))
        results = {}
        try:
            for team, process in controllers:
                output, _ = process.communicate(timeout=90)
                self.assertIn(f'team {team}', output)
                match = SUMMARY.search(output)
                self.assertIsNotNone(match, output)
                failed = set(re.findall(r"'([^']+)'", match.group(3)))
                passed = set(re.findall(r'INFO (.+?)\s+PASS ', output))
                results[team] = (process.returncode, int(match.group(1)), failed, passed, output)
        finally:
            for _, process in controllers:
                if process.poll() is None:
                    process.kill()
                    process.wait()
        return results

    def test_two_processes(self):
        for team, (code, passed_count, failed, passed, output) in self.run_starters(headless=True).items():
            with self.subTest(team=team):
                # Every sensor other than the cameras, the gripper and all motions must work headless.
                self.assertEqual(failed, CAMERA_CHECKS, output)
                self.assertEqual(code, 1, output)
                for name in ('sensor lidar', 'sensor imu', 'sensor wheel_encoders', 'gripper feedback',
                             'drive backward', 'drive forward', 'drive right', 'rotate counter-clockwise',
                             'motors (set_wheels)'):
                    self.assertIn(name, passed, output)
                for camera in CAMERA_CHECKS:
                    self.assertIn(f'{camera}'.ljust(28) + ' FAIL no sample received', output)

    @unittest.skipUnless(os.environ.get('RUN_CAMERA_GRAPHICAL') == '1', 'requires graphical Godot (display)')
    def test_two_processes_graphical(self):
        for team, (code, passed_count, failed, passed, output) in self.run_starters(headless=False).items():
            with self.subTest(team=team):
                self.assertEqual(failed, set(), output)
                self.assertEqual(code, 0, output)
                self.assertTrue(CAMERA_CHECKS <= passed, output)

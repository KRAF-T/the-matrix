"""The hardware laboratory stays opt-in and per team in a dual-robot match.

Without any experimental flag both teams see the standard configuration, have no
hardware sensor channel and cannot command ``lift_stack``. A per-team gripper flag
changes only that team's actuator.
"""
import json
import os
import socket
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

from match_sdk import MatchRobot
from test_dual_lifecycle_integration import ports

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / 'examples' / 'configs' / 'dual-team-reduced.json'
NOT_CONFIGURED = 'levage de pile non configuré'


def refusal(action):
    try:
        action()
    except Exception as error:  # the simulator refusal is raised as RuntimeError
        return str(error)
    raise AssertionError('command was accepted')


@unittest.skipUnless(os.environ.get('RUN_GODOT_INTEGRATION') == '1', 'requires Godot and local TCP ports')
class HardwareLabIsolation(unittest.TestCase):
    def run_match(self, extra, check):
        command, stream = ports(1), ports(3)
        while {command, command + 1} & {stream, stream + 1, stream + 2, stream + 3}:
            command, stream = ports(1), ports(3)
        with tempfile.TemporaryDirectory() as tmp:
            proc = subprocess.Popen(
                ['godot', '--headless', '--log-file', tmp + '/godot.log', '--path', str(ROOT), '--',
                 '--sensor-foundations', '--dual-robot', '--sensor-config=' + str(CONFIG),
                 f'--command-port={command}', f'--stream-port={stream}', *extra],
                cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 30
                while True:
                    self.assertIsNone(proc.poll(), 'Godot exited before opening its ports')
                    try:
                        socket.create_connection(('127.0.0.1', command), timeout=.2).close()
                        break
                    except OSError:
                        self.assertLess(time.monotonic(), deadline, 'command port never opened')
                        time.sleep(.1)
                with MatchRobot('yellow', command_port=command, camera_port=stream) as yellow, \
                        MatchRobot('blue', command_port=command + 1, camera_port=stream + 3) as blue:
                    yellow.ready()
                    blue.ready()
                    deadline = time.monotonic() + 10
                    while not (yellow.status().started and blue.status().started):
                        self.assertLess(time.monotonic(), deadline, 'match never started')
                        time.sleep(.05)
                    check(yellow, blue)
            finally:
                proc.terminate()
                proc.wait(10)

    def test_standard_match_exposes_nothing_experimental(self):
        standard = json.loads(CONFIG.read_text())

        def check(yellow, blue):
            for robot in (yellow, blue):
                self.assertNotIn('experimental_hardware_sensors', robot.configuration)
                self.assertNotIn('experimental_hardware', robot.configuration['simulation'])
                self.assertIn('disabled', refusal(robot.experimental_hardware_samples))
                self.assertEqual(refusal(lambda: robot.gripper('lift_stack')), NOT_CONFIGURED)
            self.assertNotIn('experimental_hardware', standard['simulation'])

        self.run_match([], check)

    def test_stack_gripper_flag_applies_to_one_team_only(self):
        for active in ('yellow', 'blue'):
            with self.subTest(active=active):
                def check(yellow, blue):
                    robots = {'yellow': yellow, 'blue': blue}
                    other = 'blue' if active == 'yellow' else 'yellow'
                    # The stack gripper exists for the flagged team: it refuses only because no stone is held.
                    self.assertNotEqual(refusal(lambda: robots[active].gripper('lift_stack')), NOT_CONFIGURED)
                    self.assertEqual(refusal(lambda: robots[other].gripper('lift_stack')), NOT_CONFIGURED)

                self.run_match(['--experimental-stack-gripper=' + active], check)


if __name__ == '__main__':
    unittest.main()

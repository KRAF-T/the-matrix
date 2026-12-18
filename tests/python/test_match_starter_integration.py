"""Run two independent starter processes against the same Godot match."""
import os
import subprocess
import time
import unittest
from test_dual_lifecycle_integration import ports
from sensor_foundations.simulation import SimulationConnection


@unittest.skipUnless(os.environ.get('RUN_GODOT_INTEGRATION') == '1', 'requires Godot and local TCP ports')
class StarterTest(unittest.TestCase):
    def test_two_processes(self):
        command, stream = ports(1), ports(3)
        while {command, command + 1} & {stream, stream + 3}:
            command, stream = ports(1), ports(3)
        godot = subprocess.Popen(['godot', '--headless', '--path', '.', '--log-file', '/tmp/starter-integration.log',
                                  '--', '--sensor-foundations', '--dual-robot', '--clean',
                                  f'--command-port={command}', f'--stream-port={stream}'],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: (godot.terminate(), godot.wait(timeout=10)) if godot.poll() is None else None)
        for _ in range(100):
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
            controllers.append(subprocess.Popen([os.environ.get('TEST_PYTHON', 'python3'), '-m',
                                                 'examples.match_starter.main', '--team', team,
                                                 '--command-port', str(cp), '--camera-port', str(sp)],
                                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True))
        try:
            for process in controllers:
                output, _ = process.communicate(timeout=20)
                self.assertEqual(process.returncode, 0, output)
                self.assertIn('state=STOP', output)
        finally:
            for process in controllers:
                if process.poll() is None:
                    process.kill()
                    process.wait()

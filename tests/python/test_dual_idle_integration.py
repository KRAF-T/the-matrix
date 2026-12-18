"""The idle opponent is ready without a controller and rejects motion commands."""
import os
import subprocess
import time
import unittest
from sensor_foundations.contracts import RobotCommand
from sensor_foundations.simulation import SimulationConnection
from test_dual_lifecycle_integration import ports


@unittest.skipUnless(os.environ.get('RUN_GODOT_INTEGRATION') == '1', 'requires Godot and local TCP ports')
class IdleOpponentTest(unittest.TestCase):
    def test_idle_mode_starts_with_one_controller(self):
        command, stream = ports(1), ports(3)
        while {command, command + 1} & {stream, stream + 3}:
            command, stream = ports(1), ports(3)
        proc = subprocess.Popen(['godot', '--headless', '--path', '.', '--log-file', '/tmp/dual-idle.log',
                                 '--', '--sensor-foundations', '--dual-idle', '--clean',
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
        with self.assertRaises(OSError):
            SimulationConnection(port=command + 1, timeout=.2)
        import socket
        with self.assertRaises(OSError):
            socket.create_connection(('127.0.0.1', stream + 3), timeout=.2)
        yellow.start()
        self.assertTrue(yellow.request('status')['started'])
        yellow.send(RobotCommand(forward=.5))
        time.sleep(.2)
        self.assertTrue(any(any(t != 0 for t in s.cumulative_ticks) for s in yellow.encoder_samples()))

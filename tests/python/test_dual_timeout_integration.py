"""Readiness timeout runs on wall time while the shared match clock is frozen."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import unittest
from sensor_foundations.simulation import SimulationConnection
from test_dual_lifecycle_integration import ports


@unittest.skipUnless(os.environ.get('RUN_GODOT_INTEGRATION') == '1', 'requires Godot and local TCP ports')
class DualTimeoutTest(unittest.TestCase):
    def test_disconnect_does_not_extend_readiness_deadline(self):
        command, stream = ports(1), ports(3)
        while {command, command + 1} & {stream, stream + 3}:
            command, stream = ports(1), ports(3)
        with tempfile.TemporaryDirectory() as tmp:
            config = json.loads(Path('sensor_config.json').read_text())
            config['simulation']['controller_ready_timeout_wall_s'] = .6
            path = Path(tmp) / 'config.json'
            path.write_text(json.dumps(config))
            proc = subprocess.Popen(['godot', '--headless', '--path', '.', '--log-file', '/tmp/dual-timeout.log',
                                     '--', '--sensor-foundations', '--dual-robot', '--clean',
                                     f'--sensor-config={path}', f'--command-port={command}', f'--stream-port={stream}'],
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
            time.sleep(.7)
            self.assertEqual(yellow.request('status')['lifecycle'], 'waiting')
            yellow.start()
            self.assertEqual(yellow.request('status')['time'], 0)
            time.sleep(.3)
            yellow.close()
            time.sleep(.15)
            blue = SimulationConnection(port=command + 1, timeout=2)
            self.addCleanup(blue.close)
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                status = blue.request('status')
                if status['ended']:
                    break
                time.sleep(.03)
            self.assertTrue(status['ended'])
            self.assertFalse(status['started'])
            self.assertEqual(status['time'], 0)
            self.assertEqual(status['lifecycle'], 'ended')
            self.assertEqual(status['end_reason'], 'controller_ready_timeout')
            with self.assertRaises(RuntimeError):
                blue.start()

    def test_running_match_is_not_ended_by_ready_timeout(self):
        command, stream = ports(1), ports(3)
        while {command, command + 1} & {stream, stream + 3}:
            command, stream = ports(1), ports(3)
        with tempfile.TemporaryDirectory() as tmp:
            config = json.loads(Path('sensor_config.json').read_text())
            config['simulation']['controller_ready_timeout_wall_s'] = .3
            path = Path(tmp) / 'config.json'
            path.write_text(json.dumps(config))
            proc = subprocess.Popen(['godot', '--headless', '--path', '.', '--log-file', '/tmp/dual-timeout-running.log',
                                     '--', '--sensor-foundations', '--dual-robot', '--clean',
                                     f'--sensor-config={path}', f'--command-port={command}', f'--stream-port={stream}'],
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
            yellow.start()
            blue.start()
            time.sleep(.5)
            for connection in (yellow, blue):
                status = connection.request('status')
                self.assertEqual(status['lifecycle'], 'running')
                self.assertEqual(status['end_reason'], '')
                self.assertGreater(status['time'], 0)

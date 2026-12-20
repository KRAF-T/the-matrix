"""The public SDK and the example programs must not reach ground truth or the raw simulator connection."""
import ast
import pathlib
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
PROGRAM_FILES = (sorted((ROOT / 'examples' / 'match_starter').glob('*.py')) + sorted((ROOT / 'examples' / 'sdk_snippets').glob('*.py'))
                 + sorted((ROOT / 'examples' / 'reference_match').glob('*.py')) + [ROOT / 'validation' / 'bench_program.py'])
FORBIDDEN_STRINGS = {'evaluation', 'camera_truth', 'recording_mode', 'recording_barrier', 'world_truth', 'ground_truth'}
FORBIDDEN_MODULES = {'sensor_foundations.simulation', 'sensor_foundations.match_recording', 'autonomy.evaluation', 'autonomy.run'}


class PublicSurfaceTest(unittest.TestCase):
    def test_programs_use_only_the_public_sdk(self):
        self.assertGreaterEqual(len(PROGRAM_FILES), 9)
        for path in PROGRAM_FILES:
            tree = ast.parse(path.read_text(), str(path))
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.module in FORBIDDEN_MODULES:
                    self.fail(f'{path.name} imports {node.module}')
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        self.assertNotIn(alias.name, FORBIDDEN_MODULES, path.name)
                if isinstance(node, ast.Attribute) and node.attr in {'connection', '_connection', 'socket'}:
                    self.fail(f'{path.name}:{node.lineno} reaches the raw connection')
                if isinstance(node, ast.Constant) and isinstance(node.value, str):
                    self.assertNotIn(node.value, FORBIDDEN_STRINGS, f'{path.name}:{node.lineno}')

    def test_sdk_exposes_no_truth_api(self):
        import match_sdk
        names = {n for n in dir(match_sdk.MatchRobot) if not n.startswith('_')}
        self.assertEqual(names, {'camera_calibrations', 'clock_offset', 'close', 'configuration', 'drive', 'gravity_m_s2',
                                 'experimental_hardware_samples', 'gripper', 'imu_mount', 'inventory', 'marker_id', 'match_session_id', 'measurements', 'owner_id',
                                 'ready', 'sensor_stream', 'session_id', 'set_wheels', 'start_sensors', 'status', 'stop', 'transport_timing',
                             'wait_started'})
        self.assertFalse({'odometry', 'pose', 'truth', 'evaluation'} & {n.lower() for n in names})

    def test_connection_refuses_leaked_odometry(self):
        import io
        import json
        from sensor_foundations.simulation import SimulationConnection

        class FakeSocket:
            def sendall(self, _): pass
        connection = object.__new__(SimulationConnection)
        import threading
        connection._lock = threading.Lock()
        connection.socket = FakeSocket()
        connection.stream = io.BytesIO(json.dumps({'ok': True, 'odometry': {'x': 1}}).encode() + b'\n')
        with self.assertRaises(ValueError):
            connection.request('status')


if __name__ == '__main__':
    unittest.main()

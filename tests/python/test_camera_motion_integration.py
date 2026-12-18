"""Opt-in graphical regression for physical camera acquisition timing."""
import os
import subprocess
import time
from pathlib import Path
import sys
import unittest


@unittest.skipUnless(os.environ.get('RUN_CAMERA_GRAPHICAL') == '1', 'requires graphical Godot, OpenCV and local ports')
class CameraMotionIntegrationTest(unittest.TestCase):
    def test_camera_truth_requires_both_evaluation_flags(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'validation'))
        from benchmark_camera_profiles import unused_port
        from sensor_foundations.simulation import SimulationConnection
        root = Path(__file__).resolve().parents[2]
        for flags, allowed in ((['--evaluation'], False), (['--camera-evaluation'], False),
                               (['--evaluation', '--camera-evaluation'], True)):
            camera_port, control_port = unused_port(), unused_port()
            process = subprocess.Popen(['godot', '--headless', '--path', str(root), '--', '--sensor-foundations',
                                        *flags, f'--command-port={control_port}', f'--stream-port={camera_port}'],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                deadline = time.monotonic() + 15
                while True:
                    try:
                        conn = SimulationConnection(port=control_port)
                        break
                    except OSError:
                        if process.poll() is not None or time.monotonic() > deadline:
                            self.fail('simulator failed to start')
                        time.sleep(.1)
                with conn:
                    if allowed:
                        self.assertEqual(conn.request('camera_truth')['camera_truth'], [])
                    else:
                        with self.assertRaises(RuntimeError):
                            conn.request('camera_truth')
            finally:
                process.terminate()
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill(); process.wait()

    def test_moving_16mp_frame_matches_current_not_previous_pose(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'validation'))
        from benchmark_match_aruco import run
        result = run('hawkeye_reference', 'robot_moving_ideal', 4)
        current = [v for frame in result['frames'] for v in frame['corner_rmse_px']]
        previous = [v for frame in result['frames'] for v in frame.get('previous_truth_corner_rmse_px', [])]
        self.assertTrue(current and previous, 'marker detections and preceding truth are required')
        self.assertLess(sum(current)/len(current), 4.0)
        self.assertGreater(sum(previous)/len(previous), sum(current)/len(current) + 5.0)
        self.assertGreater(max(f['robot_speed_mps'] for f in result['frames']), .1)
        self.assertEqual(result['truth_queue_drops'], 0)


if __name__ == '__main__':
    unittest.main()

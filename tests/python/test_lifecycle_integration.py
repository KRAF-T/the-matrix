"""Local Godot TCP lifecycle test; opt in with RUN_GODOT_INTEGRATION=1."""
import os
import subprocess
import time
import unittest
from sensor_foundations.contracts import RobotCommand
from sensor_foundations.simulation import SimulationConnection, SimulationSensorSource


@unittest.skipUnless(os.environ.get('RUN_GODOT_INTEGRATION') == '1', 'requires Godot and local TCP ports')
class LifecycleTest(unittest.TestCase):
    def launch(self):
        process = subprocess.Popen(['godot', '--headless', '--log-file', '/tmp/sensor-lifecycle.log', '--path', '.', '--', '--sensor-foundations', '--evaluation'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: self.stop(process))
        for _ in range(100):
            try:
                return process, SimulationConnection(timeout=2)
            except OSError:
                if process.poll() is not None:
                    self.fail('Godot exited before listening')
                time.sleep(.05)
        self.fail('Godot did not listen')

    @staticmethod
    def stop(process):
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=10)

    def test_disconnect_stop_and_new_session(self):
        process, first = self.launch()
        session, _ = first.calibrations()
        self.assertNotIn('odometry', first.request('status'))
        first.start()
        # Headless rendering never emits images. Encoder acquisition must continue.
        source = SimulationSensorSource(first, poll_interval=.02)
        measurements = source.measurements()
        samples = [next(measurements) for _ in range(20)]
        self.assertEqual({sample.metadata.sensor_id for sample in samples}, {'wheel_encoders', 'imu'})
        self.assertTrue(all(sample.metadata.frame_id == 'imu' for sample in samples if sample.metadata.sensor_id == 'imu'))
        imu = next(sample for sample in samples if sample.metadata.sensor_id == 'imu')
        self.assertAlmostEqual(imu.specific_force_m_s2[2], first.gravity_m_s2, places=2)
        self.assertEqual(imu.metadata.session_id, session)
        source.close()
        first.send(RobotCommand(forward=.5))
        time.sleep(.2)
        first.stream.close()
        first.socket.close()
        time.sleep(.2)
        second = SimulationConnection(timeout=2)
        with second:
            state = second.request('evaluation')['evaluation']
            self.assertIn('robot_velocity_godot_mps', state)
            self.assertIn('events', state)
            self.assertEqual(second.calibrations()[0], session)
            self.assertLess(sum(abs(x) for x in state['robot_velocity_godot_mps']), .001)
        self.stop(process)
        _, third = self.launch()
        with third:
            self.assertNotEqual(third.calibrations()[0], session)
            self.assertFalse(third.request('status')['started'])
            self.assertEqual(third.encoder_samples(), [])
            self.assertEqual(third.sensor_samples(), [])


if __name__ == '__main__':
    unittest.main()

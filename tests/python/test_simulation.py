import io
import unittest
import threading
from sensor_foundations.simulation import SimulationConnection


class FakeSocket:
    def sendall(self, value):
        self.last = value


class SimulationTest(unittest.TestCase):
    def test_rejects_ground_truth_response(self):
        source = SimulationConnection.__new__(SimulationConnection)
        source.socket = FakeSocket()
        source._lock = threading.Lock()
        source.stream = io.BytesIO(b'{"ok":true,"odometry":{"x":1}}\n')
        with self.assertRaisesRegex(ValueError, "ground truth"):
            source.request("status")
        self.assertIn(b'"sensor_only": true', source.socket.last)

    def test_encoder_sample_decoding(self):
        source = SimulationConnection.__new__(SimulationConnection)
        source.socket = FakeSocket()
        source._lock = threading.Lock()
        source.stream = io.BytesIO(b'{"ok":true,"encoder_samples":[{"metadata":{"sensor_id":"wheel_encoders","sequence":0,"acquisition_time_s":0.01,"frame_id":"robot_base"},"wheel_ids":["front_left"],"cumulative_ticks":[3],"ticks_per_revolution":1024}]}\n')
        sample, = source.encoder_samples()
        self.assertEqual(sample.cumulative_ticks, (3,))
        self.assertEqual(sample.metadata.sequence, 0)

if __name__ == '__main__':
    unittest.main()

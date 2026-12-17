import unittest
from unittest.mock import patch
from camera_stream import Frame
from sensor_foundations.contracts import CameraCalibration, LidarScan
from sensor_foundations.simulation import SimulationSensorSource


class FakeConnection:
    def calibrations(self):
        c = CameraCalibration('c', 640, 360, ((1,0,0),(0,1,0),(0,0,1)), 'none', (), 'world', ((1,0,0,0),(0,1,0,0),(0,0,1,0),(0,0,0,1)))
        return 'session', {'central': c, 'lateral': c, 'robot': c}

    def encoder_samples(self):
        return []


class SourceTest(unittest.TestCase):
    def test_rejects_mismatched_session_and_calibration(self):
        source = SimulationSensorSource(FakeConnection())
        wrong_session = Frame(0, .1, {}, session_id='other')
        with self.assertRaisesRegex(RuntimeError, 'session changed'):
            list(source._decode_frame(wrong_session))
        wrong_calibration = Frame(0, .1, {'robot': b'jpeg'}, session_id='session', calibration_ids={'robot': 'wrong'})
        with self.assertRaisesRegex(ValueError, 'calibration changed'):
            list(source._decode_frame(wrong_calibration))

    def test_embedded_legacy_lidar_not_redelivered(self):
        images = {name: b'jpeg' for name in ('central', 'lateral', 'robot')}
        frames = [Frame(0, .1, images, (1., 0.), .1), Frame(1, .133, images, (1., 0.), .1)]
        source = SimulationSensorSource(FakeConnection())
        samples = [sample for frame in frames for sample in source._decode_frame(frame)]
        self.assertFalse(any(isinstance(sample, LidarScan) for sample in samples))


if __name__ == '__main__':
    unittest.main()

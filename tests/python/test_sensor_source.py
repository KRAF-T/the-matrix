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
    def test_repeated_lidar_is_only_yielded_once(self):
        images = {name: b'jpeg' for name in ('central', 'lateral', 'robot')}
        frames = [Frame(0, .1, images, (1., 0.), .1), Frame(1, .133, images, (1., 0.), .1), Frame(2, .2, images, (1., 0.), .2)]
        with patch('camera_stream.frames', return_value=iter(frames)):
            samples = list(SimulationSensorSource(FakeConnection()).measurements())
        scans = [sample for sample in samples if isinstance(sample, LidarScan)]
        self.assertEqual([scan.scan_id for scan in scans], [0, 1])
        self.assertEqual(scans[0].valid_points, (True, False))
        self.assertIsNone(scans[0].intensity)


if __name__ == '__main__':
    unittest.main()

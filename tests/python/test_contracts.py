import math
import unittest
from sensor_foundations.contracts import (Metadata, CameraFrame, WheelEncoderSample, LidarScan, ImuSample, to_json, from_json)
from sensor_foundations.frames import (godot_to_robot_vector, robot_to_godot_vector, camera_optical_to_godot_vector, godot_to_camera_optical_vector, transform_xy, inverse_transform_xy, transform_point, inverse_transform_point, wheel_frame_transforms)


class ContractsTest(unittest.TestCase):
    def test_roundtrip(self):
        m = Metadata('sensor', 2, 1.0, 'robot_base', session_id='session')
        samples = [ImuSample(m, (0., 0., 1.), (0., 0., 9.8)),
                   CameraFrame(m, 'robot', 'jpeg', 640, 360, 'c1', b'\x00\xff'),
                   WheelEncoderSample(m, ('fl', 'rl'), (12, -3), 1024),
                   LidarScan(m, 2, .9, 1., (1., 0.), 0., .1, (0., .05), .02, 12., (True, False))]
        for sample in samples:
            self.assertEqual(from_json(type(sample), to_json(sample)), sample)

    def test_imu_contract_has_no_ground_truth_pose(self):
        import json
        sample = ImuSample(Metadata('imu', 0, 0., 'imu'), (0., 0., 0.), (0., 0., 9.8))
        self.assertEqual(set(json.loads(to_json(sample))), {'metadata', 'angular_velocity_rad_s', 'specific_force_m_s2'})

    def test_invalid_version(self):
        with self.assertRaises(ValueError):
            Metadata('s', 0, 0, 'f', schema_version=2)

    def test_rigid_3d_and_wheel_frames(self):
        rotation = ((0., -1., 0.), (0., 0., -1.), (1., 0., 0.))
        point, translation = (1., 2., 3.), (4., 5., 6.)
        self.assertEqual(transform_point(point, rotation, translation), (2., 2., 7.))
        self.assertEqual(inverse_transform_point((2., 2., 7.), rotation, translation), point)
        frames = wheel_frame_transforms(.092, .1215, .042)
        self.assertEqual(frames['front_left'][1], (.092, .1215, .042))
        self.assertEqual(frames['rear_right'][1], (-.092, -.1215, .042))
        for rotation, translation in frames.values():
            self.assertEqual(inverse_transform_point(transform_point(point, rotation, translation), rotation, translation), point)

    def test_frames(self):
        p = (1., 2., 3.)
        self.assertEqual(robot_to_godot_vector(godot_to_robot_vector(p)), p)
        self.assertEqual(godot_to_camera_optical_vector(camera_optical_to_godot_vector(p)), p)
        transformed = transform_xy(p, (3, -1, 2), math.pi/2)
        for actual, expected in zip(inverse_transform_xy(transformed, (3, -1, 2), math.pi/2), p):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(transformed, (1, 0, 5)):
            self.assertAlmostEqual(actual, expected)

if __name__ == '__main__':
    unittest.main()

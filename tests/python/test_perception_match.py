import math
import unittest
from sensor_foundations.contracts import Metadata, WheelEncoderSample, ImuSample, LidarScan
from perception_match.localization import Localizer
from perception_match.lidar import clusters, stop_required


def meta(t, sensor='encoder'):
    return Metadata(sensor, int(t * 100), t, sensor)


def encoder(t, ticks, ids=('front_left', 'rear_left', 'front_right', 'rear_right')):
    return WheelEncoderSample(meta(t), ids, ticks, 1000)


class LocalizationTests(unittest.TestCase):
    def test_forward_and_lateral_in_identifier_order(self):
        loc = Localizer(radius=1/(2*math.pi))
        loc.update_encoder(encoder(0, (0, 0, 0, 0)))
        loc.update_encoder(encoder(1, (100, 100, 100, 100)))
        self.assertAlmostEqual(loc.pose.x, .1)
        loc.update_encoder(encoder(2, (200, 0, 0, 200)))
        self.assertAlmostEqual(loc.pose.y, -.1)

    def test_gyro_disagreement_and_duplicate_time(self):
        loc = Localizer(radius=1/(2*math.pi), disagreement_rad=.01)
        loc.update_encoder(encoder(0, (0, 0, 0, 0)))
        loc.update_imu(ImuSample(meta(0, 'imu'), (0, 0, 0), (0, 0, 9.8)))
        loc.update_imu(ImuSample(meta(.1, 'imu'), (0, 0, 0), (0, 0, 9.8)))
        loc.update_encoder(encoder(.1, (-100, -100, 100, 100)))
        self.assertTrue(loc.pose.inconsistent)
        with self.assertRaises(ValueError):
            loc.update_encoder(encoder(.1, (0, 0, 0, 0)))

    def test_reject_duplicate_wheels(self):
        with self.assertRaises(ValueError):
            Localizer().update_encoder(encoder(0, (0, 0, 0, 0), ('front_left',)*4))


class LidarTests(unittest.TestCase):
    def test_filter_cluster_and_braking(self):
        scan = LidarScan(meta(1, 'lidar'), 0, .9, 1., (1., 1., 0., .3, .3), 0., .01,
                         (0., .01, .02, .03, .04), .02, 12., (True, True, False, True, True))
        found = clusters(scan)
        self.assertEqual(len(found), 2)
        self.assertFalse(stop_required(found, 0, 0))
        self.assertTrue(stop_required(found, .3, 0))
        self.assertAlmostEqual(found[1].points[0][2], .93)

class CameraTests(unittest.TestCase):
    def test_marker_detection_and_parent_transform(self):
        try:
            import cv2
            import numpy as np
            from perception_match.camera import detect
        except ImportError:
            self.skipTest('requires OpenCV and NumPy')
        if not hasattr(cv2, 'aruco'):
            self.skipTest('requires OpenCV ArUco')
        from sensor_foundations.contracts import CameraCalibration, CameraFrame
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(dictionary, 13, 160)
        image = np.full((480, 640), 255, np.uint8)
        image[160:320, 240:400] = marker
        ok, data = cv2.imencode('.jpg', image)
        self.assertTrue(ok)
        calibration = CameraCalibration('cal', 640, 480, ((600.,0.,320.),(0.,600.,240.),(0.,0.,1.)),
                                        'none', (), 'robot_base',
                                        ((1.,0.,0.,1.),(0.,1.,0.,2.),(0.,0.,1.,3.),(0.,0.,0.,1.)))
        frame = CameraFrame(meta(1, 'robot'), 'robot', 'jpeg', 640, 480, 'cal', data.tobytes())
        result = detect(frame, calibration, marker_size_m=.1)
        self.assertEqual(len(result), 1)
        self.assertAlmostEqual(result[0].position_parent_m[0], 1., delta=.005)
        self.assertAlmostEqual(result[0].position_parent_m[1], 2., delta=.005)
        self.assertAlmostEqual(result[0].position_parent_m[2], 3.377, delta=.01)
        self.assertIsInstance(result[0].ambiguous, bool)

class ControlTests(unittest.TestCase):
    def test_robot_frame_and_completion(self):
        from perception_match.control import waypoint
        from perception_match.localization import Pose
        command, done = waypoint(Pose(yaw=math.pi / 2), (0., 1., math.pi / 2))
        self.assertFalse(done)
        self.assertGreater(command.forward, 0)
        self.assertAlmostEqual(command.right, 0)
        command, done = waypoint(Pose(), (0., 0., 0.))
        self.assertTrue(done)
        self.assertEqual(command.forward, 0)

    def test_safety_stale_disagreement_and_clearance(self):
        from perception_match.control import SafetyMonitor
        from perception_match.localization import Pose
        monitor = SafetyMonitor()
        for sensor in ('camera', 'lidar', 'encoder', 'imu'):
            monitor.observe(sensor, 1.)
        self.assertFalse(monitor.check(1., Pose()).allowed)
        monitor.observe_obstacle(False)
        monitor.observe_obstacle(False)
        self.assertTrue(monitor.check(1.1, Pose()).allowed)
        self.assertFalse(monitor.check(1.5, Pose()).allowed)
        self.assertFalse(monitor.check(1.1, Pose(inconsistent=True)).allowed)
        monitor.observe_obstacle(True)
        self.assertFalse(monitor.check(1.1, Pose()).allowed)

class StrategyTests(unittest.TestCase):
    def test_safety_and_deadline_stop(self):
        from perception_match.strategy import MatchStrategy, Observation, State
        from perception_match.localization import Pose
        strategy = MatchStrategy((0, 0, 0), (1, 0, 0), (0, 0, 0))
        result = strategy.step(Observation(0, Pose(), False, 'lidar missing', None, {}))
        self.assertEqual(strategy.state, State.SAFE_STOP)
        self.assertEqual(strategy.failure, 'lidar missing')
        self.assertEqual(result.forward, 0)

    def test_target_loss_stops_without_grasp(self):
        from perception_match.strategy import MatchStrategy, Observation, State
        from perception_match.localization import Pose
        strategy = MatchStrategy((0, 0, 0), (1, 0, 0), (0, 0, 0))
        def observation(t, target=None):
            return Observation(t, Pose(), True, 'clear', target, {})
        strategy.step(observation(0))
        strategy.step(observation(1))
        strategy.step(observation(2, (.6, 0, .1)))
        self.assertEqual(strategy.state, State.APPROACH)
        command = strategy.step(observation(3))
        self.assertEqual(strategy.state, State.APPROACH)
        self.assertEqual(command.forward, 0)
        self.assertIsNone(command.gripper)
        strategy.step(observation(15))
        self.assertEqual(strategy.state, State.SAFE_STOP)

class StackTrackingTests(unittest.TestCase):
    def test_reference_level_and_ambiguity(self):
        from types import SimpleNamespace
        from perception_match.tracking import select_stack_marker
        def detection(x, y, z, ambiguous=False):
            return SimpleNamespace(position_parent_m=(x, y, z), ambiguous=ambiguous)
        top = detection(.5, 0, .275)
        lower = detection(.24, .001, .181)
        self.assertEqual(select_stack_marker([top]), (.5, 0, .275))
        self.assertEqual(select_stack_marker([lower], .275), (.24, .001, .275))
        self.assertIsNone(select_stack_marker([detection(.2, 0, .181, True)], .275))
        self.assertIsNone(select_stack_marker([detection(.2, 0, .21)], .275))

class ApproachGeometryTests(unittest.TestCase):
    def test_alignment_centres_before_advancing(self):
        from perception_match.strategy import MatchStrategy, Observation, State
        from perception_match.localization import Pose
        strategy = MatchStrategy((0, 0, 0), (0, 0, 0), (0, 0, 0))
        strategy.state = State.APPROACH
        strategy.entered = 0
        cmd = strategy.step(Observation(1, Pose(), True, 'clear', (.4, .02, .275), {}))
        self.assertEqual(cmd.forward, 0)
        self.assertLess(cmd.right, 0)
        cmd = strategy.step(Observation(2, Pose(), True, 'clear', (.4, .001, .275), {}))
        self.assertGreater(cmd.forward, 0)
        self.assertEqual(cmd.right, 0)

    def test_occlusion_prediction_is_bounded(self):
        from perception_match.localization import Pose
        from perception_match.tracking import ShortOcclusionTracker
        tracker = ShortOcclusionTracker(max_age_s=1.5, max_motion_m=.05)
        tracker.observe((.25, 0, .275), Pose(), 1.)
        self.assertAlmostEqual(tracker.predict(Pose(x=.02), 2.)[0], .23)
        self.assertIsNone(tracker.predict(Pose(x=.06), 2.))
        self.assertIsNone(tracker.predict(Pose(), 2.6))

    def test_ambiguous_rotation_requires_position_agreement(self):
        from types import SimpleNamespace
        from perception_match.tracking import select_stack_marker
        close = SimpleNamespace(position_parent_m=(.5, 0., .275), ambiguous=True, position_spread_m=.003)
        far = SimpleNamespace(position_parent_m=(.5, 0., .275), ambiguous=True, position_spread_m=.01)
        self.assertEqual(select_stack_marker([close]), (.5, 0., .275))
        self.assertIsNone(select_stack_marker([far]))

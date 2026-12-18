"""Unit tests for the sensor-only autonomy perception stack (no simulator needed)."""
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from sensor_foundations.contracts import CameraCalibration, ImuSample, LidarScan, Metadata, WheelEncoderSample  # noqa: E402

from autonomy.estimator import EstimatorConfig, StateEstimator  # noqa: E402
from autonomy.field import QUARRIES, YELLOW_CONSTRUCTION_ZONES, YELLOW_START_POSE, YELLOW_THRONE_ROOM, robot_footprint, stone_footprint  # noqa: E402
from autonomy.geometry import Pose2D, polygon_inside, wrap  # noqa: E402
from autonomy.imu import GyroHeading  # noqa: E402
from autonomy.lidar import LandmarkLocalizer, LidarConfig, LidarPerception  # noqa: E402
from autonomy.odometry import WHEELS, MecanumOdometry, WheelGeometry  # noqa: E402

try:
    import cv2
    import numpy as np
    HAVE_ARUCO = hasattr(cv2, "aruco") and hasattr(cv2.aruco, "ArucoDetector")
except ImportError:  # pragma: no cover
    HAVE_ARUCO = False

GEOM = WheelGeometry(0.042, 0.1215, 0.092)
TPR = 1024


def wheel_ticks(vx, vy, wz, dt, ticks):
    """Inverse mecanum kinematics (same convention as mecanum.gd)."""
    lever = GEOM.lever_m
    speeds = {"front_left": vx - vy - lever * wz, "rear_left": vx + vy - lever * wz,
              "front_right": vx + vy + lever * wz, "rear_right": vx - vy + lever * wz}
    return {w: ticks[w] + speeds[w] * dt / (2 * math.pi * GEOM.radius_m) * TPR for w in WHEELS}


def enc(seq, t, ticks):
    return WheelEncoderSample(Metadata("wheel_encoders", seq, t, "robot_base"), WHEELS,
                              tuple(int(round(ticks[w])) for w in WHEELS), TPR)


def imu(seq, t, wz):
    return ImuSample(Metadata("imu", seq, t, "imu"), (0.0, 0.0, wz), (0.0, 0.0, 9.8))


class OdometryTest(unittest.TestCase):
    def drive(self, vx, vy, wz, seconds=1.0, dt=0.01):
        odo = MecanumOdometry(GEOM)
        ticks = {w: 0.0 for w in WHEELS}
        total = [0.0, 0.0, 0.0]
        odo.update(enc(0, 0.0, ticks))
        for k in range(1, int(seconds / dt) + 1):
            ticks = wheel_ticks(vx, vy, wz, dt, ticks)
            inc = odo.update(enc(k, k * dt, ticks))
            total = [total[0] + inc.dx_m, total[1] + inc.dy_m, total[2] + inc.dyaw_rad]
        return total, odo

    def test_forward_lateral_rotation(self):
        (dx, dy, dyaw), _ = self.drive(0.3, 0.0, 0.0)
        self.assertAlmostEqual(dx, 0.3, delta=0.002)
        self.assertAlmostEqual(dy, 0.0, delta=0.002)
        (dx, dy, dyaw), _ = self.drive(0.0, 0.2, 0.0)
        self.assertAlmostEqual(dy, 0.2, delta=0.002)
        (dx, dy, dyaw), _ = self.drive(0.0, 0.0, 1.0)
        self.assertAlmostEqual(dyaw, 1.0, delta=0.01)

    def test_gap_and_bad_samples(self):
        odo = MecanumOdometry(GEOM)
        ticks = {w: 0 for w in WHEELS}
        odo.update(enc(0, 0.0, ticks))
        inc = odo.update(enc(3, 0.03, ticks))
        self.assertTrue(inc.gap)
        self.assertIsNone(odo.update(enc(4, 0.03, ticks)))  # non-increasing time
        self.assertEqual(odo.rejected, 1)


class GyroTest(unittest.TestCase):
    def test_bias_and_integration(self):
        g = GyroHeading()
        for k in range(50):
            g.observe_stationary(imu(k, k * 0.01, 0.002))
        self.assertAlmostEqual(g.bias, 0.002, places=9)
        g.update(imu(0, 0.0, 0.502))
        total = 0.0
        for k in range(1, 101):
            total += g.update(imu(k, k * 0.01, 0.502)).dyaw_rad
        self.assertAlmostEqual(total, 0.5, places=6)

    def test_gap_flag(self):
        g = GyroHeading()
        g.update(imu(0, 0.0, 0.0))
        self.assertTrue(g.update(imu(5, 0.5, 0.0)).gap)


class EstimatorTest(unittest.TestCase):
    def run_motion(self, vx, vy, wz_wheels, wz_gyro, seconds=2.0, dt=0.01):
        est = StateEstimator(Pose2D(0, 0, 0), MecanumOdometry(GEOM), GyroHeading(), EstimatorConfig())
        ticks = {w: 0.0 for w in WHEELS}
        est.on_imu(imu(0, 0.0, wz_gyro))
        est.on_encoders(enc(0, 0.0, ticks))
        for k in range(1, int(seconds / dt) + 1):
            t = k * dt
            est.on_imu(imu(k, t, wz_gyro))
            ticks = wheel_ticks(vx, vy, wz_wheels, dt, ticks)
            est.on_encoders(enc(k, t, ticks))
        est.flush(seconds + 1.0)
        return est

    def test_straight_line(self):
        est = self.run_motion(0.25, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(est.x, 0.5, delta=0.005)
        self.assertAlmostEqual(est.y, 0.0, delta=0.003)
        self.assertEqual(est.snapshot().confidence, "good")

    def test_gyro_dominates_heading_and_slip_detected(self):
        # Wheels claim 1 rad/s but the body turns at 0.5 rad/s (wheel slip).
        est = self.run_motion(0.0, 0.0, 1.0, 0.5)
        self.assertAlmostEqual(est.yaw, 1.0, delta=0.08)  # 0.95 gyro + 0.05 odometry
        self.assertGreaterEqual(est.slip_events, 1)

    def test_uncertainty_grows_with_travel(self):
        short = self.run_motion(0.1, 0.0, 0.0, 0.0, seconds=1.0)
        long = self.run_motion(0.3, 0.0, 0.0, 0.0, seconds=3.0)
        self.assertGreater(long.sigma_xy, short.sigma_xy)

    def test_missing_imu_falls_back_to_odometry(self):
        est = StateEstimator(Pose2D(0, 0, 0), MecanumOdometry(GEOM), GyroHeading(), EstimatorConfig())
        ticks = {w: 0.0 for w in WHEELS}
        est.on_encoders(enc(0, 0.0, ticks))
        for k in range(1, 51):
            ticks = wheel_ticks(0.0, 0.0, 0.5, 0.01, ticks)
            est.on_encoders(enc(k, k * 0.01, ticks))
        est.flush(2.0)
        self.assertGreater(est.gyro_fallbacks, 0)
        self.assertAlmostEqual(est.yaw, 0.25, delta=0.01)

    def test_absolute_fix_gating_and_direction(self):
        est = self.run_motion(0.2, 0.0, 0.0, 0.0, seconds=1.0)
        before = (est.x, est.y)
        self.assertFalse(est.apply_absolute(est.time, est.x + 1.0, est.y, est.yaw, 0.01, 0.02))
        self.assertTrue(est.apply_absolute(est.time, est.x + 0.01, est.y + 0.01, est.yaw, 0.001, 1e3, direction=(1.0, 0.0)))
        self.assertGreater(est.x, before[0])
        self.assertAlmostEqual(est.y, before[1], places=9)  # perpendicular component not observed

    def test_zero_velocity_update_needs_commanded_stop(self):
        est = StateEstimator(Pose2D(0, 0, 0), MecanumOdometry(GEOM), GyroHeading(), EstimatorConfig())
        ticks = {w: 0.0 for w in WHEELS}
        est.on_imu(imu(0, 0.0, 0.003))
        est.on_encoders(enc(0, 0.0, ticks))
        est.set_commanded_stationary(True, 0.0)
        for k in range(1, 301):
            est.on_imu(imu(k, k * 0.01, 0.003))
            est.on_encoders(enc(k, k * 0.01, ticks))
        est.flush(5.0)
        self.assertLess(abs(est.yaw), 0.003)  # a residual 3 mrad/s bias does not accumulate
        self.assertGreater(est.zupt_updates, 0)


class FieldTest(unittest.TestCase):
    def test_start_pose_inside_throne_room(self):
        self.assertTrue(polygon_inside(robot_footprint(YELLOW_START_POSE), YELLOW_THRONE_ROOM.polygon))

    def test_drop_pose_puts_stone_in_wall_centre(self):
        zone = next(z for z in YELLOW_CONSTRUCTION_ZONES if z.name == "wall_centre")
        stone = stone_footprint(0.0, 0.65, 0.0)
        self.assertTrue(zone.contains(stone))

    def test_quarries(self):
        q = next(q for q in QUARRIES if q.name == "q_center_front")
        self.assertAlmostEqual(q.center[0], -0.5, places=6)
        self.assertAlmostEqual(q.center[1], 0.0, places=6)


def scan_of(points_local, seq=0, t0=0.0, n=450):
    """Build a LiDAR scan (clockwise, 450 beams) seeing the given robot-frame points."""
    inc = -2 * math.pi / n
    d = [0.0] * n
    for x, y in points_local:
        ang = math.atan2(y, x)
        k = int(round((-ang / (2 * math.pi)) * n)) % n
        d[k] = math.hypot(x, y)
    valid = tuple(v > 0 for v in d)
    return LidarScan(Metadata("lidar", seq, t0 + 0.1, "lidar"), seq, t0, t0 + 0.1, tuple(d), 0.0, inc,
                     tuple(0.1 * k / n for k in range(n)), 0.05, 12.0, valid)


class LidarTest(unittest.TestCase):
    def test_cluster_track_and_blocking(self):
        lid = LidarPerception(LidarConfig())
        pose = Pose2D(0.0, 0.0, 0.0)
        pts = [(0.55, dy) for dy in (-0.03, -0.015, 0.0, 0.015, 0.03)]
        for k in range(3):
            lid.process(scan_of(pts, seq=k, t0=0.1 * k), lambda t: pose)
        self.assertEqual(len(lid.confirmed()), 1)
        self.assertTrue(lid.blocking(pose, 0.3, 0.0))
        self.assertFalse(lid.blocking(pose, -0.3, 0.0))  # reversing away from it

    def test_points_outside_table_and_self_are_not_obstacles(self):
        lid = LidarPerception(LidarConfig())
        pose = Pose2D(0.8, 0.0, 0.0)
        far = [(0.5, dy) for dy in (-0.02, 0.0, 0.02)]   # world x 1.3: outside the table
        own = [(0.3, dy) for dy in (-0.02, 0.0, 0.02)]   # gripper / carried stone
        for k in range(3):
            lid.process(scan_of(far + own, seq=k, t0=0.1 * k), lambda t: pose)
        self.assertEqual(len(lid.confirmed()), 0)
        self.assertTrue(lid.outside_clusters)

    def test_visible_centroid_offset(self):
        from autonomy.lidar import visible_centroid_offset
        ox, oy = visible_centroid_offset(-1.0, 0.0, 0.02, 0.03)   # seen from -x: only the -x face
        self.assertAlmostEqual(ox, -0.02)
        self.assertAlmostEqual(oy, 0.0)
        ox, oy = visible_centroid_offset(-1.0, 1.0, 0.02, 0.02)   # corner view: both faces
        self.assertAlmostEqual(ox, -0.01)
        self.assertAlmostEqual(oy, 0.01)

    def test_landmark_single_is_range_only(self):
        loc = LandmarkLocalizer((("m", 1.0, 0.0, 0.0, 0.0),), min_points=1)
        fix = loc.correction([(0.97, 0.0, 0.01, 3)], Pose2D(0.0, 0.0, 0.0), 0.02, 1.0)
        self.assertIsNotNone(fix)
        self.assertAlmostEqual(fix["x"], 0.03, places=6)
        self.assertEqual(fix["direction"], (1.0, 0.0))
        self.assertIsNone(loc.correction([(0.5, 0.5, 0.01, 3)], Pose2D(0, 0, 0), 0.02, 5.0))  # outside gate


@unittest.skipUnless(HAVE_ARUCO, "requires OpenCV >= 4.7 with aruco")
class VisionTest(unittest.TestCase):
    """Synthetic projection of a stone marker into a calibrated robot camera."""

    K = ((300.0, 0.0, 320.0), (0.0, 300.0, 180.0), (0.0, 0.0, 1.0))

    def calibration(self, cam_z=0.226):
        # optical: x right, y down, z forward -> robot_base: +X forward, +Y left
        T = ((0.0, 0.0, 1.0, 0.0), (-1.0, 0.0, 0.0, 0.0), (0.0, -1.0, 0.0, cam_z), (0.0, 0.0, 0.0, 1.0))
        return CameraCalibration("robot", 640, 360, self.K, "plumb_bob", (0.0,) * 5, "robot_base", T)

    def render(self, cal, centre, yaw=0.0, size=0.08):
        """Draw ID 13 on a vertical face whose outward normal points at -X rotated by yaw."""
        Kn = np.array(self.K)
        T = np.array(cal.parent_from_optical)
        marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 13, 240)
        pad = 60
        tile = cv2.copyMakeBorder(marker, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
        h = size / 2 * (240 + 2 * pad) / 240
        left = np.array([-math.sin(yaw), math.cos(yaw), 0.0])  # +Y rotated: viewer's left
        up = np.array([0.0, 0.0, 1.0])
        c = np.array(centre)
        world = [c + h * left + h * up, c - h * left + h * up, c - h * left - h * up, c + h * left - h * up]
        inv = np.linalg.inv(T)
        img_pts = []
        for p in world:
            q = inv[:3, :3] @ p + inv[:3, 3]
            uvw = Kn @ q
            img_pts.append(uvw[:2] / uvw[2])
        src = np.float32([[0, 0], [tile.shape[1], 0], [tile.shape[1], tile.shape[0]], [0, tile.shape[0]]])
        H = cv2.getPerspectiveTransform(src, np.float32(img_pts))
        return cv2.warpPerspective(tile, H, (640, 360), borderValue=110)

    def observe(self, centre, yaw=0.0):
        from autonomy.vision import MarkerDetector, stone_hypotheses
        cal = self.calibration()
        gray = self.render(cal, centre, yaw)
        det = MarkerDetector()
        dets = det.detect(gray, cal, {13: 0.08})
        self.assertEqual(len(dets), 1)
        return stone_hypotheses(dets[0], cal, "robot", 0.0, stats=det.stats)

    def test_stone_pose_and_level(self):
        # Marker 55.2 mm in front of a level-2 stone centred 0.45 m ahead, 1 cm left.
        stone = np.array([0.45, 0.01, 0.165])
        obs = self.observe(stone + np.array([-0.0552, 0.0, 0.0]))
        self.assertIsNotNone(obs)
        if obs.face == "ambiguous":
            self.assertEqual(obs.level, 2)
            return
        self.assertEqual(obs.face, "side")
        self.assertEqual(obs.level, 2)
        self.assertLess(np.linalg.norm(obs.center - stone), 0.01)
        self.assertLess(abs(wrap(2 * (obs.long_axis_yaw - math.pi / 2))) / 2, math.radians(4))

    def test_rotated_face_orientation(self):
        yaw = math.radians(15)
        normal = np.array([-math.cos(yaw), -math.sin(yaw), 0.0])
        stone = np.array([0.40, 0.0, 0.275])
        obs = self.observe(stone + 0.0552 * normal, yaw)
        self.assertIsNotNone(obs)
        self.assertEqual(obs.level, 3)
        if obs.face == "side":
            self.assertLess(abs(wrap(2 * (obs.long_axis_yaw - (math.pi / 2 + yaw)))) / 2, math.radians(5))

    def test_view_obstructed(self):
        from autonomy.vision import view_obstructed
        cal = self.calibration()
        scene = self.render(cal, np.array([0.40, 0.0, 0.165]))
        self.assertFalse(view_obstructed(scene))
        blocked = scene.copy()
        cv2.rectangle(blocked, (160, 72), (480, 342), 40, -1)
        self.assertTrue(view_obstructed(blocked))

    def test_columns_and_robust_estimate_ignore_ambiguous(self):
        from autonomy.vision import StoneObservation, group_columns, robust_stone_estimate

        def o(x, level, face="side"):
            return StoneObservation("robot", 0.0, "world", np.array([x, 0.0, (0.055, 0.165, 0.275)[level - 1]]),
                                    math.pi / 2, face, level, np.array([0.0, 1.0, 0.0]), 0.5, 0.1, 3.0)
        obs = [o(0.0, 1), o(0.002, 2), o(0.001, 3, "ambiguous"), o(0.5, 1)]
        cols = group_columns(obs)
        self.assertEqual(len(cols), 2)
        stack = max(cols, key=lambda c: len(c.observations))
        self.assertEqual(stack.top_level, 3)
        self.assertIsNone(robust_stone_estimate(stack.top()))  # only an ambiguous view of level 3


if __name__ == "__main__":
    unittest.main()

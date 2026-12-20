"""Unit tests for the distributed beacon perception (no simulator needed)."""
import json
import math
import socket
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from autonomy.geometry import Pose2D  # noqa: E402
from beacons.contract import (ContractError, Observation, ObservationBatch, BeaconStatus, decode, encode,  # noqa: E402
                              isotropic_covariance, peek, robot_identity)
from beacons.fusion import BeaconFusion, FusionConfig  # noqa: E402
from beacons.netem import NetworkEmulator  # noqa: E402
from beacons.receiver import ObservationReceiver  # noqa: E402
from sensor_foundations.contracts import CameraCalibration  # noqa: E402

try:
    import cv2
    import numpy as np
    HAVE_CV = hasattr(cv2, "aruco") and hasattr(cv2.aruco, "ArucoDetector")
except ImportError:  # pragma: no cover
    HAVE_CV = False

KEY_Y, KEY_B = b"y" * 32, b"b" * 32


def obs(t=1.0, x=0.1, y=0.2, yaw=0.3, kind="robot", valid=True, sigma=0.005, owner="yellow"):
    identity = robot_identity(owner, 6 if owner == "yellow" else 1) if kind == "robot" else {"object_id": None, "team": None}
    return Observation(kind, t, [x, y, 0.45] if valid else None, isotropic_covariance(sigma, 0.02), yaw, 2 * math.pi,
                       identity, valid, "ok" if valid else "too_small", {}, {"camera_id": "central"}, "id")


def batch(seq=0, team="yellow", observations=None, publish=1.0, boot="b1", boot_started=0.5):
    return ObservationBatch(team, f"{team}-central", "central", seq, publish, BeaconStatus("ok"),
                            {"frames": 1}, observations if observations is not None else [obs(owner=team)],
                            boot_id=boot, boot_started_s=boot_started)


class ContractTests(unittest.TestCase):
    def test_roundtrip(self):
        b = decode(encode(batch(3), KEY_Y), KEY_Y, "yellow")
        self.assertEqual(b.sequence, 3)
        self.assertEqual(b.observations[0].position_m, [0.1, 0.2, 0.45])
        self.assertAlmostEqual(b.observations[0].sigma_xy, 0.005)

    def test_other_team_key_rejected(self):
        with self.assertRaises(ContractError):
            decode(encode(batch(), KEY_B), KEY_Y, "yellow")

    def test_other_team_name_rejected_even_with_key(self):
        with self.assertRaises(ContractError):
            decode(encode(batch(team="blue"), KEY_Y), KEY_Y, "yellow")

    def test_tampered_rejected(self):
        packet = bytearray(encode(batch(), KEY_Y))
        packet[-5] ^= 1
        with self.assertRaises(ContractError):
            decode(bytes(packet), KEY_Y, "yellow")

    def test_invalid_content_rejected(self):
        with self.assertRaises(ContractError):
            encode(batch(observations=[obs(kind="ufo")]), KEY_Y)
        bad = obs()
        bad.position_m = [float("nan"), 0, 0]
        with self.assertRaises(ContractError):
            encode(batch(observations=[bad]), KEY_Y)

    def test_peek_reads_header(self):
        self.assertEqual(peek(encode(batch(publish=12.5), KEY_Y))["publish_time_s"], 12.5)


class FakeEstimator:
    """Records fixes; gate on a fixed sigma like StateEstimator.apply_absolute."""

    def __init__(self, pose=Pose2D(0.0, 0.0, 0.0), sigma=0.01):
        self.pose, self.sigma, self.applied = pose, sigma, []

    def pose_at(self, t):
        return self.pose

    def apply_absolute(self, t, x, y, yaw, sxy, syaw, gate_sigma=3.0):
        if math.hypot(x - self.pose.x, y - self.pose.y) > gate_sigma * math.hypot(self.sigma, sxy) + 0.01:
            return False
        self.applied.append((t, x, y, yaw))
        self.pose = Pose2D(x, y, yaw)
        return True


class FusionTests(unittest.TestCase):
    def setUp(self):
        self.log = []
        self.est = FakeEstimator()
        self.fusion = BeaconFusion(self.est, "yellow", lambda kind, **kw: self.log.append((kind, kw)))

    def test_accepts_fresh_fix_at_acquisition_time(self):
        self.fusion.on_batch(batch(observations=[obs(t=1.0, x=0.01, y=0.0, yaw=0.0)]), now_s=1.05)
        self.assertEqual(self.est.applied[0][0], 1.0)
        self.assertEqual(self.fusion.counts["own_accepted"], 1)

    def test_stale_rejected(self):
        self.fusion.on_batch(batch(observations=[obs(t=1.0, x=0.0, y=0.0)]), now_s=2.0)
        self.assertEqual(self.est.applied, [])
        self.assertEqual(self.fusion.counts["own_stale"], 1)

    def test_invalid_never_used(self):
        self.fusion.on_batch(batch(observations=[obs(valid=False)]), now_s=1.0)
        self.assertEqual(self.est.applied, [])

    def test_blue_converted_to_team_frame(self):
        fusion = BeaconFusion(self.est, "blue", lambda *a, **k: None)
        fusion.on_batch(batch(team="blue", observations=[obs(t=1.0, x=-0.01, y=0.0, yaw=math.pi, owner="blue")]), now_s=1.0)
        _, x, y, yaw = self.est.applied[0]
        self.assertAlmostEqual(x, 0.01)
        self.assertAlmostEqual(abs(math.cos(yaw)), 1.0)
        self.assertGreater(math.cos(yaw), 0.99)

    def test_relocalizes_on_consistent_rejections(self):
        # The estimate drifted 0.30 m: every fix is outside the gate; agreeing fixes re-acquire.
        for k in range(5):
            self.fusion.on_batch(batch(seq=k, observations=[obs(t=1.0 + 0.1 * k, x=0.30, y=0.0, yaw=0.0)]), now_s=1.0 + 0.1 * k)
        self.assertEqual(self.fusion.relocalizations, 1)
        self.assertAlmostEqual(self.est.pose.x, 0.30, places=3)

    def test_inconsistent_rejections_do_not_relocalize(self):
        for k in range(6):
            self.fusion.on_batch(batch(seq=k, observations=[obs(t=1.0 + 0.1 * k, x=0.3 + 0.2 * (k % 2), y=0.0)]), now_s=1.0 + 0.1 * k)
        self.assertEqual(self.fusion.relocalizations, 0)

    def test_opponent_kept_in_world_model(self):
        self.fusion.on_batch(batch(observations=[obs(x=0.5, y=-0.5, owner="blue")]), now_s=1.0)
        self.assertEqual(self.fusion.opponents(1.2), [(0.5, -0.5)])
        self.assertEqual(self.fusion.opponents(5.0), [])
        self.assertEqual(self.est.applied, [])


class LinkTests(unittest.TestCase):
    def _send_through(self, net_cfg, packets, wait=0.4):
        rx = ObservationReceiver("yellow", KEY_Y).start()
        port = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        port.bind(("127.0.0.1", 0))
        listen = port.getsockname()
        port.close()
        emu = NetworkEmulator(listen, rx.address, net_cfg)
        import threading
        th = threading.Thread(target=emu.run, daemon=True)
        th.start()
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for p in packets:
            tx.sendto(p, listen)
        tx.close()
        time.sleep(wait)
        emu.stop.set()
        th.join(timeout=2)
        items = rx.drain()
        rx.close()
        return items, emu.summary(), rx

    def test_latency_and_order(self):
        packets = [encode(batch(seq=k), KEY_Y) for k in range(5)]
        t0 = time.monotonic()
        items, summary, _ = self._send_through({"latency_ms": 50, "jitter_ms": 0}, packets)
        self.assertEqual([b.sequence for b in items], [0, 1, 2, 3, 4])
        self.assertGreaterEqual(summary["delay_ms"]["p50"], 45)

    def test_total_loss_and_outage(self):
        items, summary, _ = self._send_through({"loss": 1.0}, [encode(batch(seq=k), KEY_Y) for k in range(3)], wait=0.2)
        self.assertEqual(items, [])
        self.assertEqual(summary["dropped_loss"], 3)
        items, summary, _ = self._send_through({"outages": [{"start_s": 10, "end_s": 20}]},
                                               [encode(batch(seq=0, publish=15.0), KEY_Y), encode(batch(seq=1, publish=25.0), KEY_Y)], wait=0.2)
        self.assertEqual([b.sequence for b in items], [1])
        self.assertEqual(summary["dropped_outage"], 1)

    def test_bandwidth_queue_drops(self):
        packets = [encode(batch(seq=k), KEY_Y) for k in range(20)]
        size = len(packets[0])
        items, summary, _ = self._send_through({"bandwidth_kbps": 8, "queue_limit_bytes": 3 * size}, packets, wait=0.3)
        self.assertGreater(summary["dropped_queue"], 10)

    def test_receiver_rejects_foreign_and_duplicates(self):
        packets = [encode(batch(seq=0), KEY_Y), encode(batch(seq=0), KEY_Y), encode(batch(seq=2), KEY_Y),
                   encode(batch(seq=3, team="blue"), KEY_B), b"garbage"]
        items, _, rx = self._send_through({"latency_ms": 0, "jitter_ms": 0}, packets, wait=0.3)
        self.assertEqual([b.sequence for b in items], [0, 2])
        self.assertEqual(rx.gaps["yellow-central"], 1)
        self.assertEqual(rx.stats["stale_or_duplicate"], 1)
        self.assertEqual(sum(v for k, v in rx.stats.items() if k.startswith("rejected")), 2)


@unittest.skipUnless(HAVE_CV, "OpenCV ArUco not available")
class PipelineTests(unittest.TestCase):
    """A horizontal 70 mm plate rendered by a pinhole camera on a mast: both localisation methods."""

    def setUp(self):
        from autonomy.vision import ROBOT_TAG_HEIGHT_M
        w, h, f = 1920, 1080, 1400.0
        cam = np.array([0.0, 1.6, 1.44])            # world, above the yellow end
        target = np.array([0.3, 0.6, 0.0])
        z = target - cam
        z /= np.linalg.norm(z)
        x = np.cross(z, [0, 0, 1.0])
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        T = np.eye(4)
        T[:3, :3] = np.column_stack([x, y, z])      # parent_from_optical (optical: +x right, +y down, +z forward)
        T[:3, 3] = cam
        K = [[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]]
        self.cal = CameraCalibration("test", w, h, tuple(map(tuple, K)), "plumb_bob", (0, 0, 0, 0, 0), "world",
                                     tuple(map(tuple, T.tolist())))
        self.K, self.T, self.w, self.h = np.array(K), T, w, h
        self.height = ROBOT_TAG_HEIGHT_M

    def render(self, x, y, yaw):
        s = 0.035
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        tag = cv2.aruco.generateImageMarker(dictionary, 6, 600)
        tag = cv2.copyMakeBorder(tag, 100, 100, 100, 100, cv2.BORDER_CONSTANT, value=255)
        # tag +Y (image up) along robot +X: marker corners TL, TR, BR, BL in the plate frame
        c, sn = math.cos(yaw), math.sin(yaw)
        fwd, left = np.array([c, sn, 0]), np.array([-sn, c, 0])
        centre = np.array([x, y, self.height])
        k = s * 800 / 600                            # the 600 px marker sits in an 800 px white square
        world = [centre + k * left + k * fwd, centre - k * left + k * fwd, centre - k * left - k * fwd, centre + k * left - k * fwd]
        R, t = self.T[:3, :3], self.T[:3, 3]
        pix = []
        for p in world:
            q = R.T @ (p - t)
            pix.append([self.K[0, 0] * q[0] / q[2] + self.K[0, 2], self.K[1, 1] * q[1] / q[2] + self.K[1, 2]])
        src = np.float32([[0, 0], [800, 0], [800, 800], [0, 800]])
        H = cv2.getPerspectiveTransform(src, np.float32(pix))
        img = np.full((self.h, self.w), 150, np.uint8)
        warped = cv2.warpPerspective(tag, H, (self.w, self.h), flags=cv2.INTER_AREA, borderValue=0)
        mask = cv2.warpPerspective(np.full_like(tag, 255), H, (self.w, self.h), flags=cv2.INTER_NEAREST)
        img[mask > 0] = warped[mask > 0]
        return img

    def test_plane_localisation_accurate(self):
        from beacons.perception import BeaconPipeline
        for method, tol in (("plane", 0.006), ("pnp", 0.05)):
            p = BeaconPipeline("yellow", self.cal, camera_id="central", robot_method=method)
            out = p.process_gray(self.render(0.25, 0.55, 0.7), 2.0, 7)
            own = [o for o in out if o.kind == "robot" and o.valid]
            self.assertEqual(len(own), 1, method)
            o = own[0]
            self.assertLess(math.hypot(o.position_m[0] - 0.25, o.position_m[1] - 0.55), tol, method)
            self.assertLess(abs(math.atan2(math.sin(o.yaw_rad - 0.7), math.cos(o.yaw_rad - 0.7))), 0.05, method)
            self.assertEqual(o.source["frame_sequence"], 7)
            self.assertEqual(o.acquisition_time_s, 2.0)

    def test_identity_is_absolute(self):
        from beacons.perception import BeaconPipeline
        for beacon_team in ("yellow", "blue"):          # a blue beacon reports the yellow plate as the yellow robot
            p = BeaconPipeline(beacon_team, self.cal, camera_id="central")
            out = p.process_gray(self.render(0.25, 0.55, 0.7), 2.0, 7)
            self.assertEqual([(o.kind, o.identity["object_id"], o.identity["marker"]["id"]) for o in out],
                             [("robot", "yellow/robot", 6)])


if __name__ == "__main__":
    unittest.main()

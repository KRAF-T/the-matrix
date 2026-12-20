"""DISTRIBUTED-PERCEPTION-001 finalisation: schema 2 identities, beacon restarts, compact encoding, priorities,
adaptive rate and coverage grids (no simulator needed)."""
import math
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from beacons.contract import (CELL_OCCLUDED, CELL_VISIBLE, BeaconStatus, ContractError, Observation,  # noqa: E402
                              ObservationBatch, coverage_cell, decode, encode, isotropic_covariance, peek, rle,
                              robot_identity, unrle)
from beacons.node import AdaptiveRate, BeaconNode  # noqa: E402
from beacons.receiver import ObservationReceiver, decode_report, encode_report  # noqa: E402
from tests.python.test_beacons import KEY_B, KEY_Y, batch, obs  # noqa: E402

try:
    import cv2  # noqa: F401
    HAVE_CV = True
except ImportError:  # pragma: no cover
    HAVE_CV = False


def coverage(cells, nx=4, ny=2):
    return {"cell_m": 0.5, "x0": -1.0, "y0": -0.5, "nx": nx, "ny": ny, "height_m": 0.45, "rle": rle(cells)}


class SchemaTwoTests(unittest.TestCase):
    def test_invalid_observation_has_no_position(self):
        encode(batch(observations=[obs(valid=False)]), KEY_Y)            # position None: accepted
        bad = obs(valid=False)
        bad.position_m = [0.0, 0.0, 0.0]
        with self.assertRaises(ContractError):
            encode(batch(observations=[bad]), KEY_Y)

    def test_boot_id_required_and_identity_team_checked(self):
        with self.assertRaises(ContractError):
            encode(batch(boot=""), KEY_Y)
        bad = obs()
        bad.identity = {"team": "green"}
        with self.assertRaises(ContractError):
            encode(batch(observations=[bad]), KEY_Y)

    def test_coverage_grid_is_checked(self):
        encode(ObservationBatch("yellow", "yellow-central", "central", 0, 1.0, BeaconStatus("ok"), {"frames": 1}, [],
                                boot_id="b", coverage=coverage([1, 1, 2, 0, 0, 0, 1, 1])), KEY_Y)
        with self.assertRaises(ContractError):
            encode(ObservationBatch("yellow", "yellow-central", "central", 0, 1.0, BeaconStatus("ok"), {"frames": 1},
                                    [], boot_id="b", coverage=coverage([1, 1, 2])), KEY_Y)

    def test_coverage_lookup(self):
        c = coverage([1, 1, 2, 0, 0, 0, 1, 1])
        self.assertEqual(coverage_cell(c, -0.9, -0.4), 1)
        self.assertEqual(coverage_cell(c, 0.1, -0.4), 2)
        self.assertEqual(coverage_cell(c, 0.6, 0.1), 1)
        self.assertIsNone(coverage_cell(c, 1.5, 0.0))
        self.assertEqual(unrle(rle([0, 0, 1, 2, 2])), [0, 0, 1, 2, 2])


class CompactTests(unittest.TestCase):
    def full_batch(self):
        stone = Observation("stone", 1.234, [0.2, -0.3, 0.05], isotropic_covariance(0.02, 0.1), 0.4, math.pi,
                            {"object_id": None, "team": None, "marker": {"family": "aruco_4x4_50", "id": 13},
                             "level": 2, "face": "top"}, True, "ok", {}, {"camera_id": "central", "frame_sequence": 9})
        invalid = obs(t=1.2, valid=False, owner="blue")
        return ObservationBatch("yellow", "yellow-central", "central", 7, 1.25, BeaconStatus("ok", 10, 9, 1, 1.234, 12.5, 11.0),
                                {"frames": 2, "first_time_s": 1.2, "last_time_s": 1.234, "kinds": ["robot", "stone"]},
                                [obs(t=1.234, x=0.123, y=-0.456, yaw=-2.5), invalid, stone], {"send_mono_us": 123456789},
                                "0123456789abcdef", 0.5, coverage([1, 1, 2, 0, 0, 0, 1, 1]), 3)

    def test_roundtrip_keeps_content(self):
        original = self.full_batch()
        b = decode(encode(original, KEY_Y, compact=True), KEY_Y, "yellow")
        self.assertEqual((b.sequence, b.boot_id, b.boot_started_s, b.publish_time_s, b.dropped), (7, "0123456789abcdef", 0.5, 1.25, 3))
        own, invalid, stone = b.observations
        self.assertEqual(own.identity["object_id"], "yellow/robot")
        self.assertEqual(own.identity["marker"]["id"], 6)
        self.assertAlmostEqual(own.position_m[0], 0.123, places=3)
        self.assertAlmostEqual(own.yaw_rad, -2.5, places=3)
        self.assertAlmostEqual(own.sigma_xy, 0.005, places=4)
        self.assertEqual((invalid.valid, invalid.position_m, invalid.validity, invalid.team), (False, None, "too_small", "blue"))
        self.assertEqual((stone.kind, stone.identity["level"], stone.yaw_period_rad), ("stone", 2, math.pi))
        self.assertEqual(b.coverage["rle"], [[1, 2], [2, 1], [0, 3], [1, 2]])
        self.assertEqual(b.analysed["kinds"], ["robot", "stone"])
        self.assertEqual(b.diag["send_mono_us"], 123456789)

    def test_compact_is_much_smaller(self):
        b = self.full_batch()
        self.assertLess(len(encode(b, KEY_Y, compact=True)) * 4, len(encode(b, KEY_Y)))

    def test_compact_authenticated_and_peekable(self):
        packet = encode(self.full_batch(), KEY_Y, compact=True)
        self.assertEqual(peek(packet)["publish_time_s"], 1.25)
        with self.assertRaises(ContractError):
            decode(packet, KEY_B, "yellow")
        tampered = bytearray(packet)
        tampered[-3] ^= 1
        with self.assertRaises(ContractError):
            decode(bytes(tampered), KEY_Y, "yellow")


class RestartTests(unittest.TestCase):
    def setUp(self):
        self.rx = ObservationReceiver("yellow", KEY_Y)

    def tearDown(self):
        self.rx.close()

    def test_new_boot_restarts_sequence(self):
        self.assertEqual(self.rx.accept(batch(seq=0, boot="a", boot_started=1.0), 0), "new_beacon")
        self.assertEqual(self.rx.accept(batch(seq=40, boot="a", boot_started=1.0), 0), "next")
        self.assertEqual(self.rx.accept(batch(seq=0, boot="b", boot_started=30.0), 0), "restart")   # was dropped before
        self.assertEqual(self.rx.accept(batch(seq=1, boot="b", boot_started=30.0), 0), "next")
        self.assertEqual(self.rx.restarts["yellow-central"], 1)

    def test_late_packet_of_old_boot_dropped(self):
        self.rx.accept(batch(seq=5, boot="a", boot_started=1.0), 0)
        self.rx.accept(batch(seq=0, boot="b", boot_started=30.0), 0)
        self.assertEqual(self.rx.accept(batch(seq=6, boot="a", boot_started=1.0), 0), "stale_boot")
        self.assertEqual(self.rx.accept(batch(seq=0, boot="z", boot_started=10.0), 0), "stale_boot")  # started earlier
        self.assertEqual(self.rx.accept(batch(seq=1, boot="b", boot_started=30.0), 0), "next")

    def test_report_roundtrip(self):
        packet = encode_report({"beacon_id": "yellow-central", "received": 3}, KEY_Y)
        self.assertEqual(decode_report(packet, KEY_Y)["received"], 3)
        self.assertIsNone(decode_report(packet, KEY_B))


class AdaptiveRateTests(unittest.TestCase):
    def test_aimd(self):
        rate = AdaptiveRate({"enabled": True, "min_hz": 2, "max_hz": 20, "step_hz": 1}, 10)
        rate.on_report(0.0, 0.0, 20.0)
        self.assertEqual(rate.hz, 11)
        rate.on_report(0.5, 0.2, 20.0)                  # loss
        self.assertEqual(rate.hz, 5.5)
        rate.on_report(1.0, 0.0, 900.0)                 # queueing delay
        self.assertEqual(rate.hz, 2.75)
        rate.tick(5.0)                                  # reports lost too
        self.assertEqual(rate.hz, 2.0)


class PriorityTests(unittest.TestCase):
    def node(self, **cfg):
        from beacons.node import NodeConfig
        node = BeaconNode.__new__(BeaconNode)           # publication logic only: no camera, no pipeline
        node.team, node.cfg, node.stats = "yellow", NodeConfig.from_dict(cfg), {"coalesced": 0}
        return node

    def test_coalesce_and_rank(self):
        node = self.node()
        node.pending = [obs(t=1.0, owner="blue"), obs(t=1.1, valid=False), obs(t=1.0), obs(t=1.1, owner="blue"),
                        obs(t=1.05)]
        out = node._prioritised()
        self.assertEqual([(o.team, o.acquisition_time_s, o.valid) for o in out],
                         [("yellow", 1.05, True), ("blue", 1.1, True)])
        self.assertEqual(node.stats["coalesced"], 3)


@unittest.skipUnless(HAVE_CV, "OpenCV not available")
class CoverageModelTests(unittest.TestCase):
    def test_shadow_behind_a_robot_and_masked_region(self):
        import numpy as np
        from beacons.perception import CoverageModel
        from sensor_foundations.contracts import CameraCalibration
        # Camera 1.5 m above the yellow edge, looking at the table centre.
        cam, target = np.array([0.0, 1.7, 1.5]), np.array([0.0, 0.0, 0.0])
        z = (target - cam) / np.linalg.norm(target - cam)
        x = np.cross(z, [0, 0, 1.0])
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = np.column_stack([x, y, z]), cam
        cal = CameraCalibration("c", 1920, 1080, ((1100.0, 0, 960.0), (0, 1100.0, 540.0), (0, 0, 1.0)), "none", (),
                                "world", tuple(map(tuple, T.tolist())))
        model = CoverageModel(cal, min_side_px=10)
        grid = model.grid()
        self.assertEqual(coverage_cell(grid, 0.0, 0.0), CELL_VISIBLE)
        shadowed = model.grid(occluders=[(0.0, 0.3)])
        self.assertEqual(coverage_cell(shadowed, 0.0, 0.3), CELL_VISIBLE)          # the robot itself
        # At plate height a 0.5 m robot hides only a thin band right behind it (camera 1.5 m high).
        self.assertEqual(coverage_cell(shadowed, 0.0, 0.06), CELL_OCCLUDED)
        self.assertEqual(coverage_cell(shadowed, 0.0, -0.2), CELL_VISIBLE)
        masked = model.grid(mask_region=(0.0, 0.0, 1.0, 1.0))
        self.assertEqual(coverage_cell(masked, 0.0, 0.0), CELL_OCCLUDED)


@unittest.skipUnless(HAVE_CV, "OpenCV not available")
class ReducedDetectionTests(unittest.TestCase):
    """Downsampled detection: small markers are refused, the others confirmed at full resolution."""

    def frame(self, w, h):
        import cv2
        from beacons.resolution_study import DEFAULT_CALIBRATION, PLATES, Renderer, calibration_at
        from sensor_foundations.contracts import CameraCalibration, from_json
        cal = calibration_at(from_json(CameraCalibration, __import__("json").dumps(DEFAULT_CALIBRATION)), w, h)
        img, shown = Renderer(cal).render(PLATES)
        return cal, cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tobytes(), shown

    def errors(self, out, shown):
        errs = []
        for o in out:
            if o.valid:
                truth = min((s for s in shown if s[0] == o.identity["marker"]["id"]),
                            key=lambda s: math.hypot(s[1] - o.position_m[0], s[2] - o.position_m[1]))
                errs.append(1000 * math.hypot(truth[1] - o.position_m[0], truth[2] - o.position_m[1]))
        return errs

    def test_small_markers_refused_not_mislocated(self):
        from beacons.perception import BeaconPipeline
        for (w, h), detection in (((1920, 1080), {"scale": 0.5}), ((2328, 1748), {"decode_reduced": 2}),
                                  ((2328, 1748), {"scale": 0.25})):
            cal, jpeg, shown = self.frame(w, h)
            pipeline = BeaconPipeline("yellow", cal, camera_id="central", detection=detection)
            out = pipeline.process_jpeg(jpeg, 1.0, 0)
            self.assertTrue(all(e < 5.0 for e in self.errors(out, shown)), (w, detection, self.errors(out, shown)))
            refused = [o for o in out if not o.valid and o.validity == "too_small" and "detect_side_px" in o.quality]
            self.assertGreater(len(refused), 0, (w, detection))
            self.assertTrue(all(o.position_m is None and o.quality["detect_side_px"] < 16 for o in refused))
            self.assertEqual(pipeline.rejected_reduced, len(refused))

    def test_full_resolution_confirmation_keeps_accuracy(self):
        from beacons.perception import BeaconPipeline
        cal, jpeg, shown = self.frame(4624, 3472)
        out = BeaconPipeline("yellow", cal, camera_id="central", detection={"scale": 0.5}).process_jpeg(jpeg, 1.0, 0)
        errs = self.errors(out, shown)
        self.assertEqual(len(errs), len(shown))
        self.assertLess(max(errs), 2.0)

    def test_unknown_detection_option_refused(self):
        from beacons.perception import BeaconPipeline
        cal, _, _ = self.frame(640, 360)
        with self.assertRaises(ValueError):
            BeaconPipeline("yellow", cal, detection={"scal": 0.5})


class SupervisedIsolationTests(unittest.TestCase):
    def test_each_team_gets_only_its_own_link(self):
        import json
        import tempfile
        from beacons.supervised import SupervisedBeacons
        with tempfile.TemporaryDirectory() as tmp:
            sensors = Path(tmp) / "sensors.json"
            sensors.write_text(json.dumps({"simulation": {"cameras": {"central": {"hz": 5}},
                                                          "pami": {"enabled": True, "team": "yellow"}}}))
            sb = SupervisedBeacons({"cameras": {"central": {"hz": 10}}, "out_dir": str(Path(tmp) / "out")}, str(sensors), ROOT)
            derived = json.loads(sb.sensor_config.read_text())["simulation"]
            self.assertEqual(derived["cameras"]["central"], {"hz": 10, "enabled": True})
            self.assertTrue(derived["beacons"]["withhold_from_robot"])
            self.assertEqual(sb.pami_team, "yellow")
            self.assertNotEqual(sb.keys["yellow"], sb.keys["blue"])
            self.assertNotEqual(sb.robot_ports["yellow"], sb.robot_ports["blue"])

            class D:
                reports_address = ("127.0.0.1", 1)
            sb.deployments = {"yellow": D(), "blue": D()}
            yellow, blue = sb.robot_env("yellow"), sb.robot_env("blue")
            self.assertEqual(yellow["MATRIX_BEACON_KEY"], sb.keys["yellow"].hex())
            self.assertNotIn(sb.keys["blue"].hex(), json.dumps(yellow))
            self.assertNotIn(sb.keys["yellow"].hex(), json.dumps(blue))
            self.assertEqual(sb.station_env("yellow")["MATRIX_STATION_BEACON_KEY"], sb.keys["yellow"].hex())

    def test_other_team_batches_rejected_by_receiver(self):
        rx = ObservationReceiver("yellow", KEY_Y)
        try:
            with self.assertRaises(ContractError):
                decode(encode(batch(team="blue"), KEY_B), KEY_Y, "yellow")       # blue key
            with self.assertRaises(ContractError):
                decode(encode(batch(team="blue"), KEY_Y), KEY_Y, "yellow")       # yellow key leaked, blue name
        finally:
            rx.close()


if __name__ == "__main__":
    unittest.main()

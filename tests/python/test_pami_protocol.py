"""PR 19 finalisation: versioned assignments and revocation, lossy radio, TF-Luna no-return, unknown vs observed
free, local autonomy without radio, analysed-observation input of the team station (offline, no Godot)."""
import json
import math
import random
import unittest
from pathlib import Path

from pami.assignment import AssignmentState, StationAssignments
from pami.controller import PamiController, PamiPolicy
from pami.link import RadioMessage, RangeSample
from pami.paths import PATHS, START_POSES
from team_station.observations import (AnalysedObservation, PushSource, WorldModel, from_beacon_observation)
from team_station.selection import choose
from tests.python.test_pami import Plant, in_douve, run

ROOT = Path(__file__).resolve().parents[2]
PROFILE = json.loads((ROOT / "pami_profiles.json").read_text())["douve_v1"]
PAMIS = {"pami_1": "far", "pami_2": "near"}


def message(payload, sent, received=None):
    return RadioMessage("station", sent, sent if received is None else received, payload)


def assign(path_id, t, seq, received=None):
    return message({"type": "assign", "version": [t, seq], "path_id": path_id}, t, received)


class AssignmentProtocolTest(unittest.TestCase):
    def test_revocation_replaces_an_earlier_path(self):
        controller, plant = PamiController("far", PROFILE), Plant("far")
        self.assertEqual(controller.on_radio(assign("far/opp_far", 80.0, 1), 80.0)["type"], "ack")
        reply = controller.on_radio(assign(None, 83.0, 2), 83.0)
        self.assertEqual((reply["type"], reply["path_id"]), ("ack", None))
        self.assertEqual(controller.state, "hold")
        run(controller, plant, t0=83.0)
        self.assertEqual((plant.x, plant.y), START_POSES["far"][:2])   # neither the old path nor the fallback
        self.assertIn("revoked", [e["event"] for e in controller.events])

    def test_revocation_then_new_path(self):
        controller = PamiController("far", PROFILE)
        controller.on_radio(assign("far/opp_far", 80.0, 1), 80.0)
        controller.on_radio(assign(None, 81.0, 2), 81.0)
        controller.on_radio(assign("far/opp_centre", 82.0, 3), 82.0)
        self.assertEqual((controller.state, controller.path.path_id), ("wait_release", "far/opp_centre"))

    def test_duplicates_stale_and_expired_copies_change_nothing(self):
        controller = PamiController("far", PROFILE)
        controller.on_radio(assign("far/opp_far", 80.0, 1), 80.0)
        controller.on_radio(assign(None, 81.0, 2), 81.0)
        duplicate = controller.on_radio(assign(None, 81.0, 2, received=81.3), 81.3)
        self.assertEqual(duplicate["type"], "ack")
        late_copy = controller.on_radio(assign("far/opp_far", 80.0, 1, received=81.4), 81.4)   # reordered
        self.assertEqual((late_copy["type"], late_copy["current"]), ("stale", [81.0, 2]))
        expired = controller.on_radio(assign("far/opp_centre", 82.0, 3, received=84.5), 84.5)  # 2.5 s in flight
        self.assertEqual((expired["type"], expired["reason"]), ("nack", "expired"))
        self.assertEqual(controller.state, "hold")
        counts = controller.assignment.counts
        self.assertEqual((counts["duplicate"], counts["stale"], counts["expired"]), (1, 1, 1))

    def test_same_version_with_other_content_is_refused(self):
        state = AssignmentState()
        state.receive({"version": [80.0, 1], "path_id": "far/opp_far"}, 80, 80, lambda p: None)
        reply, changed = state.receive({"version": [80.0, 1], "path_id": "far/opp_near"}, 80, 80, lambda p: None)
        self.assertEqual((reply["reason"], changed, state.path_id), ("conflicting version", False, "far/opp_far"))

    def test_malformed_is_refused(self):
        controller = PamiController("far", PROFILE)
        reply = controller.on_radio(message({"type": "assign", "version": "x", "path_id": "far/opp_far"}, 80), 80)
        self.assertEqual(reply["reason"], "malformed")
        self.assertIsNone(controller.path)

    def test_no_change_after_departure(self):
        controller = PamiController("far", PROFILE)
        controller.on_radio(assign("far/opp_far", 80.0, 1), 80.0)
        controller.on_range(RangeSample(1, 85.3, "valid", 3.0))
        controller.step(85.3)
        reply = controller.on_radio(assign(None, 85.35, 2), 85.35)
        self.assertEqual((reply["type"], reply["reason"]), ("nack", "already running"))
        self.assertEqual(controller.state, "running")


class StationAssignmentsTest(unittest.TestCase):
    def test_resend_until_matching_ack(self):
        station = StationAssignments(resend_after_s=0.3)
        self.assertEqual(station.decide(80.0, {"pami_1": "far/opp_far"}, PAMIS), ["pami_1", "pami_2"])
        sent = dict(station.due(80.0))
        self.assertIsNone(sent["pami_2"]["path_id"])                     # explicit "stay home"
        self.assertEqual(station.due(80.1), [])
        self.assertEqual(len(station.due(80.31)), 2)                     # resent, nothing acked yet
        version = sent["pami_1"]["version"]
        self.assertEqual(station.on_reply("pami_1", {"type": "ack", "version": version, "path_id": "far/opp_far"}, 80.4),
                         "confirmed")
        self.assertEqual(station.on_reply("pami_1", {"type": "ack", "version": version, "path_id": "far/opp_far"}, 80.5),
                         "duplicate")
        self.assertEqual([i for i, _ in station.due(80.7)], ["pami_2"])
        self.assertEqual(station.pending(), ["pami_2"])

    def test_ack_through_json_with_unrounded_time_and_float_seq(self):
        station = StationAssignments()
        station.decide(80.0083333333431, {"pami_1": "far/opp_far"}, {"pami_1": "far"})
        payload = json.loads(json.dumps(dict(station.due(80.0083333333431))["pami_1"]))
        pami = PamiController("far", PROFILE)
        reply = pami.on_radio(RadioMessage("station", 80.0083, 80.03, payload), 80.03)
        reply["version"] = [reply["version"][0], float(reply["version"][1])]      # as Godot's JSON returns it
        self.assertEqual(station.on_reply("pami_1", json.loads(json.dumps(reply)), 80.05), "confirmed")
        self.assertEqual(station.pending(), [])

    def test_old_or_mismatched_acks_do_not_confirm(self):
        station = StationAssignments()
        station.decide(80.0, {"pami_1": "far/opp_far"}, {"pami_1": "far"})
        old = dict(station.due(80.0))["pami_1"]["version"]
        station.decide(81.0, {}, {"pami_1": "far"})                       # revocation: new version
        self.assertEqual(station.on_reply("pami_1", {"type": "ack", "version": old, "path_id": "far/opp_far"}, 81.1),
                         "old_version")
        new = dict(station.due(81.0))["pami_1"]
        self.assertIsNone(new["path_id"])
        self.assertEqual(station.on_reply("pami_1", {"type": "ack", "version": new["version"], "path_id": "far/opp_far"}, 81.2),
                         "path_mismatch")
        self.assertEqual(station.pending(), ["pami_1"])
        self.assertEqual(station.on_reply("pami_1", {"type": "ack", "version": new["version"], "path_id": None}, 81.3),
                         "confirmed")

    def test_nack_stops_resending(self):
        station = StationAssignments()
        station.decide(80.0, {"pami_1": "far/opp_far"}, {"pami_1": "far"})
        version = dict(station.due(80.0))["pami_1"]["version"]
        self.assertEqual(station.on_reply("pami_1", {"type": "nack", "version": version, "path_id": "far/opp_far",
                                                     "reason": "already running"}, 80.1), "refused")
        self.assertEqual(station.due(81.0), [])
        self.assertEqual(station.pending(), ["pami_1"])


class LossyRadio:
    """Latency + jitter (reordering), loss, duplication and an outage window, in both directions."""

    def __init__(self, rng, loss=0.3, duplicate=0.3, latency=0.02, jitter=0.4, outage=None):
        self.rng, self.loss, self.duplicate, self.latency, self.jitter, self.outage = rng, loss, duplicate, latency, jitter, outage
        self.queue = []

    def down(self, t):
        return self.outage is not None and self.outage[0] <= t < self.outage[1]

    def send(self, t, to, payload):
        if self.down(t) or self.rng.random() < self.loss:
            return
        for _ in range(2 if self.rng.random() < self.duplicate else 1):
            self.queue.append((t + self.latency + self.rng.random() * self.jitter, to, t, payload))

    def deliver(self, t):
        ready = [m for m in self.queue if m[0] <= t]
        self.queue = [m for m in self.queue if m[0] > t]
        return [m for m in sorted(ready) if not self.down(t)]


class LossyRadioScenarioTest(unittest.TestCase):
    """Station changes its mind several times over a bad radio; the PAMI must end on the last confirmed decision."""

    PLAN = [(80.0, {"pami_1": "far/opp_far"}), (81.0, {"pami_1": "far/opp_centre"}), (82.5, {}),
            (83.5, {"pami_1": "far/opp_near"}), (84.5, {})]

    def scenario(self, seed, outage=None):
        rng = random.Random(seed)
        radio = LossyRadio(rng, outage=outage)
        station = StationAssignments(resend_after_s=0.3)
        pami = PamiController("far", PROFILE)
        plan = list(self.PLAN)
        t, applied = 80.0, []
        while t < 85.25:
            if plan and t >= plan[0][0]:
                station.decide(t, plan.pop(0)[1], {"pami_1": "far"})
            for to, payload in station.due(t):
                radio.send(t, to, payload)
            for _, to, sent, payload in radio.deliver(t):
                if to == "pami_1":
                    reply = pami.on_radio(RadioMessage("station", sent, t, payload), t)
                    if reply:
                        radio.send(t, "station", reply)
                else:
                    station.on_reply("pami_1", payload, t)
            applied.append(pami.assignment.version)
            t = round(t + 0.01, 4)
        return station, pami, [v for v in applied if v is not None]

    def test_versions_only_move_forward_and_confirmed_decision_is_held(self):
        confirmed = 0
        for seed in range(40):
            with self.subTest(seed=seed):
                station, pami, applied = self.scenario(seed)
                self.assertEqual(applied, sorted(applied))                # never back to an older decision
                link = station.links["pami_1"]
                if link.acked == link.version:                            # last decision confirmed
                    confirmed += 1
                    self.assertEqual(pami.state, "hold")
                    self.assertIsNone(pami.path)
                if pami.assignment.version is not None:
                    self.assertLessEqual(pami.assignment.version, link.version)
        # 30 % loss each way (49 % round trips) and up to 0.8 s round trip, 0.75 s between the last decision and the
        # departure: most last decisions are still confirmed thanks to the resends (28 of 40 seeds).
        self.assertGreaterEqual(confirmed, 20)

    def test_outage_keeps_last_received_decision(self):
        station, pami, _ = self.scenario(3, outage=(82.0, 86.0))         # revocation at 82.5 never arrives
        self.assertEqual(station.pending(), ["pami_1"])
        self.assertIn(pami.assignment.path_id, ("far/opp_far", "far/opp_centre"))
        self.assertEqual(pami.state, "wait_release")


class RangeNoReturnTest(unittest.TestCase):
    def go(self, no_return_is_clear, window=(87.0, 88.0)):
        def tf_luna(t, plant):
            return ("no_return", None) if window[0] <= t < window[1] else ("valid", 3.0)
        controller, plant = PamiController("far", PROFILE, PamiPolicy(no_return_is_clear=no_return_is_clear)), Plant("far")
        trace = run(controller, plant, range_fn=tf_luna, path_id="far/opp_far")
        return controller, plant, {round(t, 3): (x, y) for t, x, y, _ in trace}

    def test_no_return_not_clear_stops_a_moving_pami(self):
        controller, plant, positions = self.go(False)
        moving = math.dist(positions[86.9], positions[86.5]) > 0.05
        stopped = [p for t, p in positions.items() if 87.6 <= t < 88.0]
        self.assertTrue(moving)
        self.assertLess(math.dist(stopped[0], stopped[-1]), 1e-6)
        self.assertIn("unknown_stop", [e["event"] for e in controller.events])
        self.assertEqual(controller.state, "arrived")                      # resumed once the TF-Luna saw again
        self.assertTrue(in_douve(plant, "opp_far"))

    def test_no_return_not_clear_blocks_departure(self):
        controller, plant, _ = self.go(False, window=(80.0, 101.0))
        self.assertEqual((plant.x, plant.y), START_POSES["far"][:2])

    def test_no_return_clear_keeps_moving(self):
        controller, _, positions = self.go(True)
        self.assertGreater(math.dist(positions[87.9], positions[87.1]), 0.1)
        self.assertNotIn("unknown_stop", [e["event"] for e in controller.events])

    def test_no_return_during_obstacle_hysteresis_restarts_the_clear_timer(self):
        controller = PamiController("far", PROFILE, PamiPolicy(no_return_is_clear=False))
        controller.on_radio(assign("far/opp_far", 80.0, 1), 80.0)
        controller.on_range(RangeSample(1, 86.0, "valid", 0.2))
        controller.step(86.0)
        controller.on_range(RangeSample(2, 86.05, "valid", 3.0))
        controller.step(86.05)
        controller.on_range(RangeSample(3, 86.3, "no_return", None))
        self.assertEqual(controller.step(86.3).reason, "range no_return")
        controller.on_range(RangeSample(4, 86.6, "valid", 3.0))
        self.assertEqual(controller.step(86.6).reason, "waiting clear")       # 0.5 s counted again from 86.6
        controller.on_range(RangeSample(5, 87.15, "valid", 3.0))
        self.assertEqual(controller.step(87.15).state, "running")
        self.assertEqual(controller.step(87.15).reason, "")


class AutonomyTest(unittest.TestCase):
    def test_no_radio_at_all_uses_the_on_board_plan(self):
        for ecurie, expected in (("far", "far/opp_far"), ("near", "near/opp_near")):
            with self.subTest(ecurie=ecurie):
                controller, plant = PamiController(ecurie, PROFILE), Plant(ecurie)
                run(controller, plant)
                self.assertEqual((controller.path_source, controller.path.path_id), ("fallback", expected))
                self.assertTrue(in_douve(plant, PATHS[expected].douve))

    def test_explicit_stay_home_is_obeyed_without_radio_afterwards(self):
        controller, plant = PamiController("far", PROFILE), Plant("far")
        controller.on_radio(assign(None, 80.0, 1), 80.0)
        run(controller, plant)
        self.assertEqual((plant.x, plant.y), START_POSES["far"][:2])


class UnknownVersusFreeTest(unittest.TestCase):
    def test_without_coverage_every_path_is_unknown(self):
        choice = choose(PAMIS, "yellow", [])
        self.assertEqual(set(choice.status.values()), {"unknown"})
        self.assertEqual(choice.assignment, {"pami_1": "far/opp_far", "pami_2": "near/opp_near"})
        self.assertEqual(choose(PAMIS, "yellow", [], unknown_policy="avoid").assignment, {})

    def test_observed_free_path_is_preferred_for_the_same_douves(self):
        def only_left_half(x, y, now_s):                  # pami_2's corridor is seen, not pami_1's far side
            return x < 0.0
        choice = choose(PAMIS, "yellow", [], observed=only_left_half, now_s=82.0)
        self.assertEqual(choice.status["near/opp_near"], "free")
        self.assertEqual(choice.status["far/opp_far"], "unknown")
        self.assertEqual(choice.unknown_paths, 1)
        avoid = choose(PAMIS, "yellow", [], observed=only_left_half, now_s=82.0, unknown_policy="avoid")
        self.assertEqual(avoid.assignment, {"pami_2": "near/opp_near"})

    def test_everything_observed_and_empty_is_free(self):
        choice = choose(PAMIS, "yellow", [], observed=lambda x, y, t: True, now_s=82.0)
        self.assertEqual(set(choice.status.values()), {"free"})
        self.assertEqual(choice.unknown_paths, 0)


class ObservationInputTest(unittest.TestCase):
    def test_push_source_feeds_obstacles_and_coverage(self):
        source = PushSource("beacons")
        world = WorldModel([source], max_age_s=1.0)
        self.assertFalse(world.observed(0.78, 0.4, 81.0))
        source.push([AnalysedObservation("opponent_robot", 0.78, 0.40, 81.0, "beacon-1", identity="aruco-1")],
                    coverage=lambda x, y, t: True)
        world.update(81.2)
        self.assertTrue(world.observed(0.78, 0.4, 81.2))
        choice = choose({"pami_1": "far"}, "yellow", world.obstacles(81.2), observed=world.observed, now_s=81.2)
        self.assertEqual(choice.status["far/opp_far"], "blocked")
        self.assertEqual(world.obstacles(82.5), [])                    # forgotten after max_age_s

    def test_beacon_observation_record_mapping(self):
        record = {"kind": "robot", "acquisition_time_s": 81.5, "position_m": [0.1, 1.1, 0.45],
                  "covariance": [[1e-4, 0, 0], [0, 4e-4, 0], [0, 0, 1e-4]], "valid": True,
                  "identity": {"object_id": "yellow/robot", "team": "yellow", "marker": {"family": "aruco_4x4_50", "id": 6}},
                  "source": {"camera_id": "central"}}
        obs = from_beacon_observation(record, "yellow")
        self.assertEqual((obs.kind, obs.x, obs.y, obs.time_s, obs.identity, obs.source),
                         ("own_robot", 0.1, 1.1, 81.5, "yellow/robot", "central"))
        self.assertAlmostEqual(obs.sigma_m, 0.02)
        self.assertEqual(from_beacon_observation(record, "blue").kind, "opponent_robot")   # absolute identity
        self.assertIsNone(from_beacon_observation({**record, "valid": False, "position_m": None}, "yellow"))
        self.assertIsNone(from_beacon_observation({"kind": "stone"}, "yellow"))

    def test_occluded_is_neither_free_nor_unknown(self):
        hidden = lambda x, y, t: "occluded" if y > 0.6 else "visible"          # noqa: E731
        choice = choose({"pami_1": "far"}, "yellow", [], state=hidden, now_s=82.0)
        self.assertIn("occluded", choice.status.values())
        self.assertTrue(all(v == "occluded" for k, v in choice.status.items() if choice.occluded[k] > 0))
        avoid = choose({"pami_1": "far"}, "yellow", [], state=hidden, now_s=82.0, unknown_policy="avoid")
        self.assertTrue(all(choice.status[p] == "free" for p in avoid.assignment.values()))
        two = PushSource("a"), PushSource("b")
        two[0].push([], coverage=type("C", (), {"state": lambda self, x, y, t: "occluded", "observed": lambda self, *a: False})())
        world = WorldModel(two)
        self.assertEqual(world.state(0, 0, 0), "occluded")
        two[1].push([], coverage=lambda x, y, t: True)
        self.assertEqual(world.state(0, 0, 0), "visible")                      # another source sees it

    def test_beacon_source_maps_batches_and_coverage(self):
        from beacons.contract import BeaconStatus, Observation, ObservationBatch, isotropic_covariance, rle, robot_identity
        from team_station.beacons import BeaconSource

        class FakeReceiver:
            def __init__(self, batches):
                self.batches = batches

            def drain(self):
                out, self.batches = self.batches, []
                return out

            def summary(self):
                return {"restarts": {}, "sequence_gaps": {}, "kbps": 0}

            def close(self):
                pass
        opponent = Observation("robot", 81.0, [0.78, 0.40, 0.45], isotropic_covariance(0.01), 0.0, 6.28,
                               robot_identity("blue", 1), True, "ok", {}, {"camera_id": "central"}, "o1")
        grid = {"cell_m": 1.0, "x0": -1.0, "y0": -1.5, "nx": 2, "ny": 3, "height_m": 0.45, "rle": rle([1] * 5 + [2])}
        batch = ObservationBatch("yellow", "yellow-central", "central", 0, 81.05, BeaconStatus("ok"),
                                 {"frames": 1, "last_time_s": 81.0}, [opponent], {}, "b1", 0.0, grid)
        source = BeaconSource("yellow", b"k" * 32, 0, coverage_max_age_s=1.0, receiver=FakeReceiver([batch]))
        world = WorldModel([source])
        world.update(81.1)
        self.assertEqual([(o.label, round(o.x, 2)) for o in world.obstacles(81.1)], [("opponent_robot", 0.78)])
        self.assertEqual(world.state(-0.5, -1.0, 81.1), "visible")
        self.assertEqual(world.state(0.5, 1.0, 81.1), "occluded")
        self.assertEqual(world.state(0.5, 1.0, 82.5), "unknown")              # stale grid: a silent beacon sees nothing

    def test_station_does_not_need_the_video_stream(self):
        import ast
        for name in ("main.py", "observations.py", "selection.py", "beacons.py"):
            tree = ast.parse((ROOT / "team_station" / name).read_text())
            top_level = {a.name for n in tree.body if isinstance(n, ast.Import) for a in n.names}
            top_level |= {n.module for n in tree.body if isinstance(n, ast.ImportFrom) and n.module}
            self.assertFalse({"cv2", "camera_stream", ".perception", "perception"} & top_level, name)


class CameraCoverageTest(unittest.TestCase):
    def test_coverage_needs_view_resolution_and_a_recent_frame(self):
        try:
            import cv2  # noqa: F401
        except ImportError:
            self.skipTest("OpenCV missing")
        from sensor_foundations.contracts import CameraCalibration
        from team_station.perception import CameraCoverage
        # 1280x720 camera 2 m above the table centre, looking straight down; optical x = world x, y = -world y.
        calibration = CameraCalibration("top", 1280, 720, ((900.0, 0, 640.0), (0, 900.0, 360.0), (0, 0, 1.0)), "none", (),
                                        "world", ((1, 0, 0, 0), (0, -1, 0, 0), (0, 0, -1, 2.0), (0, 0, 0, 1)))
        coverage = CameraCoverage({"top": calibration}, max_age_s=1.0)
        self.assertFalse(coverage.observed(0.0, 0.0, 81.0))           # no frame yet
        coverage.saw("top", 80.5)
        self.assertTrue(coverage.observed(0.0, 0.0, 81.0))
        self.assertFalse(coverage.observed(1.4, 0.0, 81.0))           # outside the image (half width ~1.1 m)
        self.assertFalse(coverage.observed(0.0, 0.0, 81.6))           # frame too old


if __name__ == "__main__":
    unittest.main()

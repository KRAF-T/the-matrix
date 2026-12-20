"""PAMI douve V1 integration: geometry, on-board controller, station choice, scoring (offline, no Godot)."""
import ast
import json
import math
import unittest
from pathlib import Path

from autonomy.field import YELLOW_ECURIES, opponent_douves, pami_footprint, team_douves, team_ecuries
from autonomy.geometry import Pose2D
from autonomy.scoring import score_pamis
from pami.controller import PamiController, PamiPolicy
from pami.link import MotorEncoderSample, RadioMessage, RangeSample
from pami.paths import PATHS, START_POSES, check_consistency, opponent_douves_team_frame
from team_station.selection import Obstacle, choose, path_clearance


def assign(path_id, t=80.0, seq=1, received=None):
    """Radio message carrying a versioned assignment (pami.assignment)."""
    return RadioMessage("station", t, t if received is None else received,
                        {"type": "assign", "version": [t, seq], "path_id": path_id})

ROOT = Path(__file__).resolve().parents[2]
PROFILE = json.loads((ROOT / "pami_profiles.json").read_text())["douve_v1"]
CONFIG = json.loads((ROOT / "examples/configs/pami-yellow.json").read_text())["simulation"]["pami"]


class GeometryTest(unittest.TestCase):
    def test_paths_and_start_poses(self):
        self.assertEqual(check_consistency(), [])
        self.assertEqual(len(PATHS), 6)

    def test_simulator_config_matches_field_map(self):
        rects = {e.name.removeprefix("ecurie_"): [e.x_min, e.x_max, e.y_min, e.y_max] for e in YELLOW_ECURIES}
        self.assertEqual(CONFIG["ecuries_world"], rects)
        for unit in CONFIG["units"]:
            for a, b in zip(unit["start_world"], START_POSES[unit["ecurie"]]):
                self.assertAlmostEqual(a, b)

    def test_team_symmetry_is_a_rotation(self):
        for yellow, blue in zip(team_douves("yellow"), team_douves("blue")):
            self.assertAlmostEqual(blue.center[0], -yellow.center[0])
            self.assertAlmostEqual(blue.center[1], -yellow.center[1])
        self.assertTrue(all(z.center[1] < 0 for z in opponent_douves("yellow")))
        self.assertTrue(all(e.y_min < 0 for e in team_ecuries("blue")))
        self.assertEqual(set(opponent_douves_team_frame()), {"opp_far", "opp_centre", "opp_near"})


class Plant:
    """Ideal differential drive with the profile's ramps, producing integer motor counts (no slip)."""

    def __init__(self, ecurie, radius_error=0.0):
        self.x, self.y, self.yaw = START_POSES[ecurie]
        self.v = [0.0, 0.0]
        self.angle = [0.0, 0.0]
        self.r = PROFILE["geometry"]["wheel_diameter_m"] / 2
        self.r_true = self.r * (1 + radius_error)
        self.b = PROFILE["geometry"]["wheel_track_m"]

    def step(self, cmd, dt):
        d = PROFILE["drive"]
        for i, target in enumerate(cmd):
            target = max(-d["wheel_target_speed_limit_m_s"], min(d["wheel_target_speed_limit_m_s"], target))
            accelerating = abs(target) > abs(self.v[i]) and (self.v[i] == 0 or target * self.v[i] > 0)
            limit = (d["wheel_acceleration_limit_m_s2"] if accelerating else d["wheel_braking_limit_m_s2"]) * dt
            self.v[i] += max(-limit, min(limit, target - self.v[i]))
            self.angle[i] += self.v[i] / self.r * dt
        vl, vr = (v / self.r * self.r_true for v in self.v)
        self.yaw += (vr - vl) / self.b * dt
        self.x += (vl + vr) / 2 * math.cos(self.yaw) * dt
        self.y += (vl + vr) / 2 * math.sin(self.yaw) * dt

    def counts(self):
        e = PROFILE["encoder"]
        return tuple(math.floor(a * e["gear_ratio"] / (2 * math.pi) * e["motor_counts_per_revolution_x4"]) for a in self.angle)


def run(controller, plant, t0=80.0, t1=100.0, dt=1 / 120, range_fn=lambda t, plant: ("valid", 3.0), path_id=None):
    t, seq, trace = t0, 0, []
    if path_id:
        controller.on_radio(assign(path_id, t0), t0)
    cmd = None
    while t < t1:
        seq += 1
        if seq % 6 == 0:
            status, d = range_fn(t, plant)
            controller.on_range(RangeSample(seq, t, status, d if status == "valid" else None))
        if seq % 2 == 0:
            controller.on_encoders(MotorEncoderSample(seq, t, plant.counts()))
            cmd = controller.step(t)
        if cmd:
            plant.step((cmd.left_m_s, cmd.right_m_s), dt)
        trace.append((t, plant.x, plant.y, cmd.state if cmd else None))
        t += dt
    return trace


def in_douve(plant, douve_name):
    zone = opponent_douves_team_frame()[douve_name]
    return zone.overlaps(pami_footprint(Pose2D(plant.x, plant.y, plant.yaw)))


class ControllerTest(unittest.TestCase):
    def test_each_path_reaches_its_douve_after_release(self):
        for path in PATHS.values():
            with self.subTest(path=path.path_id):
                controller, plant = PamiController(path.ecurie, PROFILE), Plant(path.ecurie)
                trace = run(controller, plant, path_id=path.path_id)
                moved = [t for t, x, y, _ in trace if math.dist((x, y), START_POSES[path.ecurie][:2]) > 1e-4]
                self.assertGreaterEqual(moved[0], PamiPolicy().release_time_s)
                self.assertEqual(controller.state, "arrived")
                self.assertTrue(in_douve(plant, path.douve))

    def test_encoder_only_odometry_tolerates_radius_error(self):
        controller, plant = PamiController("far", PROFILE), Plant("far", radius_error=0.01)
        run(controller, plant, path_id="far/opp_far")
        self.assertTrue(in_douve(plant, "opp_far"))

    def test_without_path_and_without_fallback_it_stays_home(self):
        controller, plant = PamiController("near", PROFILE, PamiPolicy(autonomous_fallback=False)), Plant("near")
        run(controller, plant)
        self.assertEqual((plant.x, plant.y), START_POSES["near"][:2])

    def test_stop_and_resume_on_the_same_path(self):
        def obstacle(t, plant):           # something 0.3 m ahead between 87 and 89 s, clear afterwards
            return ("valid", 0.30) if 87.0 <= t < 89.0 else ("valid", 3.0)
        controller, plant = PamiController("far", PROFILE), Plant("far")
        trace = run(controller, plant, range_fn=obstacle, path_id="far/opp_far")
        positions = {round(t, 3): (x, y) for t, x, y, _ in trace}
        during = [p for t, p in positions.items() if 87.6 <= t < 89.0]   # braking from 0.45 m/s at 1 m/s2 ends by ~87.5 s
        self.assertLess(math.dist(during[0], during[-1]), 1e-6)       # stopped
        kinds = [e["event"] for e in controller.events]
        self.assertIn("obstacle_stop", kinds)
        self.assertIn("resume", kinds)
        resume = next(e["t"] for e in controller.events if e["event"] == "resume")
        self.assertGreaterEqual(resume, 89.0 + PamiPolicy().clear_time_s - 0.06)
        self.assertEqual(controller.state, "arrived")

    def test_stale_or_invalid_range_stops(self):
        for status in ("invalid", "below_min_range"):
            with self.subTest(status=status):
                controller, plant = PamiController("far", PROFILE), Plant("far")
                run(controller, plant, range_fn=lambda t, p, s=status: (s, None), path_id="far/opp_far")
                self.assertEqual((plant.x, plant.y), START_POSES["far"][:2])
        controller, plant = PamiController("far", PROFILE), Plant("far")
        controller.on_radio(assign("far/opp_far"), 80)
        self.assertEqual(controller.step(86.0).left_m_s, 0.0)        # never received a range sample

    def test_zero_output_at_the_end(self):
        controller = PamiController("far", PROFILE)
        controller.on_radio(assign("far/opp_near"), 80)
        controller.on_range(RangeSample(1, 99.85, "valid", 3.0))
        command = controller.step(99.9)
        self.assertEqual((command.left_m_s, command.right_m_s, command.state), (0.0, 0.0, "ended"))

    def test_rejects_foreign_path_and_late_change(self):
        controller = PamiController("far", PROFILE)
        reply = controller.on_radio(assign("near/opp_near", seq=1), 80)
        self.assertEqual(reply["type"], "nack")
        controller.on_radio(assign("far/opp_far", seq=2), 80)
        controller.on_range(RangeSample(1, 85.3, "valid", 3.0))
        controller.step(85.3)
        reply = controller.on_radio(assign("far/opp_centre", 85.4, seq=3), 85.4)
        self.assertEqual(reply["type"], "nack")
        self.assertEqual(controller.path.path_id, "far/opp_far")


class SelectionTest(unittest.TestCase):
    PAMIS = {"pami_1": "far", "pami_2": "near"}

    def test_free_table_sends_both_to_distinct_short_paths(self):
        choice = choose(self.PAMIS, "yellow", [])
        self.assertEqual(choice.assignment, {"pami_1": "far/opp_far", "pami_2": "near/opp_near"})
        self.assertEqual(choice.distinct_douves, 2)

    def test_blocked_corridor_keeps_that_pami_home(self):
        robot_in_far_corridor = Obstacle(0.78, 0.40, 0.21, "opponent_robot")
        choice = choose(self.PAMIS, "yellow", [robot_in_far_corridor])
        self.assertNotIn("pami_1", choice.assignment)
        self.assertEqual(choice.assignment["pami_2"], "near/opp_near")
        self.assertLess(path_clearance(PATHS["far/opp_far"], "yellow", [robot_in_far_corridor]), 0)

    def test_blocked_target_switches_douve(self):
        robot_on_near_douve = Obstacle(-0.62, -0.68, 0.21, "opponent_robot")
        choice = choose(self.PAMIS, "yellow", [robot_on_near_douve])
        self.assertEqual(choice.distinct_douves, 2)
        self.assertNotIn("opp_near", {PATHS[p].douve for p in choice.assignment.values()})


class ScoringTest(unittest.TestCase):
    def pami(self, pami_id, x, y, yaw=0.0, removed=False, team="yellow"):
        return {"id": pami_id, "team": team, "pose_world": [x, y, yaw], "removed": removed}

    def test_distinct_douves(self):
        far = opponent_douves_team_frame()["opp_far"].center
        near = opponent_douves_team_frame()["opp_near"].center
        self.assertEqual(score_pamis([self.pami("a", *far), self.pami("b", *near)], "yellow")["points"], 10)
        self.assertEqual(score_pamis([self.pami("a", *far), self.pami("b", *far)], "yellow")["points"], 5)
        self.assertEqual(score_pamis([self.pami("a", *far, removed=True)], "yellow")["points"], 0)
        self.assertEqual(score_pamis([self.pami("a", 0.85, 1.42)], "yellow")["points"], 0)
        self.assertEqual(score_pamis([self.pami("a", *far)], "blue")["points"], 0)

    def test_partial_overlap_counts(self):
        zone = opponent_douves_team_frame()["opp_centre"]          # x in [-0.2, 0.2], y in [-0.5497, -0.3497]
        edge = self.pami("a", 0.0, -0.3497 + 0.058 - 0.02, -math.pi / 2)   # nose (58 mm ahead) 2 cm inside the line
        self.assertEqual(score_pamis([self.pami("a", 0.0, -0.3497 + 0.058 + 0.005, -math.pi / 2)], "yellow")["points"], 0)
        self.assertEqual(score_pamis([edge], "yellow")["douves"], [next(z.name for z in opponent_douves("yellow") if z.center == zone.center)])


class NoGroundTruthTest(unittest.TestCase):
    def test_runtime_modules_do_not_import_evaluation(self):
        for path in list((ROOT / "pami").glob("*.py")) + list((ROOT / "team_station").glob("*.py")):
            tree = ast.parse(path.read_text())
            modules = {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) and n.module}
            modules |= {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
            self.assertFalse({"autonomy.scoring", "autonomy.evaluation", "match_supervisor"} & modules, path.name)


if __name__ == "__main__":
    unittest.main()

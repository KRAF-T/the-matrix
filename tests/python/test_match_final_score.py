"""Final score computed by the supervisor and options of the end-of-match screen."""
import unittest

import match_supervisor


def final_state(yellow_world_xy, blue_world_xy):
    """Minimal simulator final state (Godot axes: world (x, y) is Godot (-y, ., -x))."""
    def godot(x, y):
        return [-y, 0.0, -x]
    return {"time_s": 100.0, "robot_position_godot_m": godot(*yellow_world_xy), "robot_rotation_godot_rad": [0, 0, 0],
            "opponent_position_godot_m": godot(*blue_world_xy), "opponent_rotation_godot_rad": [0, 0, 0],
            "stones": [], "events": []}


class FinalScoreTest(unittest.TestCase):
    def test_both_teams_are_scored_in_their_own_frame(self):
        # Each robot at its own start position (mirrored through the table centre): same arrival score for both.
        score, detail = match_supervisor.compute_final_score(final_state((0.0, 1.16), (0.0, -1.16)))
        self.assertEqual(set(score), {"yellow", "blue", "partial"})
        self.assertTrue(score["partial"])
        self.assertEqual(score["yellow"], detail["yellow"]["total"])
        self.assertEqual(score["blue"], detail["blue"]["total"])
        self.assertEqual(score["yellow"], score["blue"])

    def test_a_robot_far_from_its_throne_room_gets_no_arrival_points(self):
        score, detail = match_supervisor.compute_final_score(final_state((0.0, -1.16), (0.0, -1.16)))
        # Yellow sits on the blue side, blue on its own side: the arrival points differ.
        self.assertEqual(detail["yellow"]["arrival"], 0)
        self.assertGreater(detail["blue"]["arrival"], 0)
        self.assertGreater(score["blue"], score["yellow"])


class OptionsTest(unittest.TestCase):
    base = {"yellow": ["true"], "blue": ["true"]}

    def test_hold_requires_the_dashboard(self):
        with self.assertRaises(ValueError):
            match_supervisor.run({**self.base, "hold_after_match": True})

    def test_options_are_booleans(self):
        with self.assertRaises(ValueError):
            match_supervisor.run({**self.base, "headless": False, "dashboard": True, "hold_after_match": "yes"})
        with self.assertRaises(ValueError):
            match_supervisor.run({**self.base, "mode": "scripted", "final_score": True})
        with self.assertRaises(ValueError):          # PAMI programs need simulation.pami in the sensor config
            match_supervisor.run({**self.base, "pamis": {"pami_1": ["true"]}})


if __name__ == "__main__":
    unittest.main()

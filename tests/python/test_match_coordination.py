"""MATCH-COORDINATION-001 offline tests: corridors, durations, director, intent link, station source, strategy wiring."""
import math
import socket
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from autonomy.coordination.corridors import PamiCorridors, STATION_LAST_DECISION_S  # noqa: E402
from autonomy.coordination.director import Director, DirectorConfig, Objective, objective_points  # noqa: E402
from autonomy.coordination.durations import ActionFit, DurationConfig, DurationModel, DurationTable  # noqa: E402
from autonomy.coordination.intent import SIZE, Intent, IntentSender, decode, encode  # noqa: E402
from autonomy.coordination.strategy import (CoordinatedFullStrategy, CoordinatedStackStrategy,  # noqa: E402
                                            CoordinationConfig, coordination_from)
from autonomy.full_match import PlanConfig  # noqa: E402
from autonomy.stack_match import StackPlanConfig  # noqa: E402
from autonomy.strategy import StrategyConfig  # noqa: E402

KEY = b"k" * 32


def quiet(*_a, **_k):
    pass


class CorridorTest(unittest.TestCase):
    def setUp(self):
        self.c = PamiCorridors()

    def test_throne_room_is_clear_and_wall_drop_pose_blocks_the_far_corridor(self):
        self.assertEqual(self.c.blocked_by(0.0, 1.30), set())
        self.assertEqual(self.c.blocked_by(0.606, 0.644), {"far"})
        self.assertEqual(self.c.blocked_by(-0.606, 0.644), {"near"})

    def test_same_criterion_as_the_station(self):
        # the station refuses a path when robot disc 0.21 + PAMI half width 0.0515 + margin 0.05 is not respected
        from team_station.selection import PAMI_HALF_WIDTH_M
        self.assertEqual(PAMI_HALF_WIDTH_M, 0.0515)
        self.assertGreaterEqual(self.c.clear_radius_m, 0.21 + 0.0515 + 0.05)

    def test_clear_deadline_precedes_the_last_station_decision(self):
        self.assertLess(self.c.clear_by_s, STATION_LAST_DECISION_S)

    def test_nearest_clear_point_leaves_the_band(self):
        x, y = self.c.nearest_clear_point(0.61, 0.64)
        self.assertEqual(self.c.blocked_by(x, y), set())
        self.assertLess(math.dist((x, y), (0.61, 0.64)), 0.6)

    def test_leg_exposure(self):
        self.assertEqual(self.c.exposure_along((0.0, 1.3), (0.2, 1.3)), set())
        self.assertIn("far", self.c.exposure_along((0.2, 0.6), (0.7, 0.6)))


class DurationTest(unittest.TestCase):
    def model(self):
        return DurationModel(DurationConfig(), DurationTable(cycle={"stack": ActionFit(10.0, 5.0)}, exit_s={"stack": 3.0},
                                                             return_=ActionFit(2.0, 4.0)))

    def test_estimate_grows_with_distance_and_carries_a_margin(self):
        m = self.model()
        self.assertAlmostEqual(m.cycle_s("stack", 0.0), 10.0 * m.cfg.safety)
        self.assertGreater(m.cycle_s("stack", 2.0), m.cycle_s("stack", 1.0))

    def test_online_correction_is_bounded_and_deterministic(self):
        a, b = self.model(), self.model()
        for _ in range(20):
            a.observe(10.0, 100.0)
        self.assertAlmostEqual(a.scale, a.cfg.max_scale, places=3)
        for _ in range(20):
            a.observe(10.0, 1.0)
        self.assertAlmostEqual(a.scale, a.cfg.min_scale, places=3)
        for m in (a, b):
            m.observe(10.0, 15.0)
        self.assertNotEqual(a.scale, 1.0)
        b2 = self.model()
        b2.observe(10.0, 15.0)
        self.assertEqual(b.scale, b2.scale)

    def test_table_round_trip(self):
        t = DurationTable()
        again = DurationTable(cycle={k: ActionFit(**v) for k, v in t.to_json()["cycle"].items()})
        self.assertEqual(t.cycle["stack"], again.cycle["stack"])

    def test_packaged_table_loads(self):
        self.assertGreater(DurationTable.load().cycle["stack"].fixed_s, 0)


def objective(oid, cycle, work, drop, exit_, exposure=(), blocks=(), legs=("stack",), stones=3):
    return Objective(oid, cycle, legs, stones, work, drop, exit_, frozenset(exposure), frozenset(blocks))


class DirectorTest(unittest.TestCase):
    def setUp(self):
        table = DurationTable(cycle={"stack": ActionFit(12.0, 4.0)}, exit_s={"stack": 3.0}, return_=ActionFit(3.0, 4.0))
        self.d = DurationModel(DurationConfig(safety=1.0), table)
        self.objs = [objective("far", 0, (0.4, 1.0), (0.4, 0.8), (0.6, 0.8), exposure={"far"}),
                     objective("near", 1, (-0.4, 1.0), (-0.4, 0.8), (-0.6, 0.8), exposure={"near"}),
                     objective("mid", 2, (0.0, 0.6), (0.0, 0.5), (0.0, 0.3))]

    def director(self, **kw):
        return Director(self.objs, self.d, PamiCorridors(), DirectorConfig(**kw))

    def test_points(self):
        self.assertEqual(objective_points(3), 8)
        self.assertEqual(objective_points(2), 2)

    def test_picks_every_objective_when_time_allows_and_is_deterministic(self):
        a, b = self.director().plan(0.0, (0.0, 1.3)), self.director().plan(0.0, (0.0, 1.3))
        self.assertEqual(sorted(a.sequence), ["far", "mid", "near"])
        self.assertEqual(a.sequence, b.sequence)
        self.assertEqual(a.candidates, b.candidates)

    def test_corridor_is_a_value_not_a_veto(self):
        # "far" would end after the preferred clear time (84 s) but before the latest one (88.5 s): its 8 points still
        # outweigh the 20 % of a PAMI it costs, so it is worth starting; beyond the latest time the PAMI is lost
        d = self.director()
        far = self.objs[0]
        self.assertGreater(d.net_value(far, 87.6), 0.0)
        self.assertGreater(d.net_value(far, 95.0), 0.0)
        self.assertLess(d.net_value(far, 87.6), d.net_value(far, 60.0))
        self.assertLess(d.net_value(far, 95.0), d.net_value(far, 87.6))

    def test_cheap_objective_that_blocks_a_corridor_late_is_dropped(self):
        cheap = objective("cheap", 3, (0.4, 1.0), (0.4, 0.8), (0.6, 0.8), exposure={"far"}, stones=1)
        d = Director([cheap], self.d, PamiCorridors(), DirectorConfig(min_expected_gain=0.0))
        self.assertEqual(d.plan(0.0, (0.0, 1.3)).sequence, ["cheap"])           # early: the corridor is free again by 85 s
        self.assertEqual(d.plan(80.0, (0.0, 1.3)).sequence, [])                 # late: 1 point against a PAMI
        self.assertLess(d.net_value(cheap, 87.0), 0.0)
        self.assertGreater(d.net_value(cheap, 60.0), 0.0)

    def test_exposed_objectives_go_before_unexposed_ones_when_time_is_short(self):
        plan = self.director().plan(55.0, (0.0, 1.3))
        self.assertIn(plan.sequence[0], ("far", "near"))
        self.assertEqual(plan.sequence[-1], "mid") if len(plan.sequence) == 3 else None

    def test_nothing_fits_then_go_home(self):
        plan = self.director().plan(88.0, (0.0, 1.3))
        self.assertEqual(plan.sequence, [])

    def test_home_must_be_reachable_in_time(self):
        plan = self.director(arrive_by_s=40.0).plan(0.0, (0.0, 1.3))
        self.assertLessEqual(plan.end_s, 40.0)
        self.assertLess(len(plan.sequence), 3)

    def test_failures_and_opponents_lower_the_expected_value(self):
        d = self.director()
        base = d.p_success(self.objs[0])
        d.mark_failed("far")
        self.assertLess(d.p_success(self.objs[0]), base)
        self.assertLess(d.p_success(self.objs[1], opponents=[(-0.4, 0.9)]), d.p_success(self.objs[1]))

    def test_opponent_on_a_site_changes_the_choice_when_time_is_short(self):
        d = self.director()
        plan = d.plan(40.0, (0.0, 1.3), opponents=[(0.4, 0.9)])
        self.assertNotEqual(plan.sequence[:1], ["far"])

    def test_unavailable_and_done_are_never_chosen(self):
        d = self.director()
        d.mark_failed("near", unavailable=True)
        d.mark_done("mid")
        self.assertEqual(d.plan(0.0, (0.0, 1.3)).sequence, ["far"])

    def test_built_wall_blocks_the_neighbouring_quarry(self):
        objs = [objective("outer", 0, (0.4, 1.0), (0.4, 0.8), (0.6, 0.8), blocks=()),
                objective("diag", 1, (0.4, 0.5), (0.6, 0.6), (0.7, 0.5), blocks={"outer"})]
        d = Director(objs, self.d, PamiCorridors(), DirectorConfig())
        self.assertEqual(d.plan(0.0, (0.0, 1.3)).sequence, ["outer", "diag"])      # outer must precede diag
        d.mark_done("diag")
        self.assertNotIn("outer", d.plan(0.0, (0.0, 1.3)).sequence)


class IntentTest(unittest.TestCase):
    def intent(self, **kw):
        base = dict(t_s=83.4, seq=7, phase="RETURN", x=0.61, y=0.55, yaw=-1.57, sigma_xy_m=0.01,
                    corridors=frozenset({"far"}), clear_by_s=84.0, objective=2, carrying=True, hold=False, plan_final=True)
        base.update(kw)
        return Intent(**base)

    def test_round_trip_and_size(self):
        data = encode(self.intent(), KEY)
        self.assertEqual(len(data), SIZE)
        self.assertLessEqual(SIZE, 32)
        got = decode(data, KEY)
        self.assertEqual(got.phase, "RETURN")
        self.assertEqual(got.corridors, frozenset({"far"}))
        self.assertAlmostEqual(got.x, 0.61, places=2)
        self.assertAlmostEqual(got.clear_by_s, 84.0, places=1)
        self.assertTrue(got.plan_final and got.carrying and not got.hold)

    def test_unknown_clear_time(self):
        self.assertIsNone(decode(encode(self.intent(clear_by_s=None), KEY), KEY).clear_by_s)

    def test_forged_truncated_or_other_version_messages_are_rejected(self):
        data = encode(self.intent(), KEY)
        self.assertIsNone(decode(data, b"z" * 32))
        self.assertIsNone(decode(data[:-1], KEY))
        self.assertIsNone(decode(data[:5] + bytes([data[5] ^ 1]) + data[6:], KEY))
        self.assertIsNone(decode(b"", KEY))
        bad = bytearray(data)
        bad[1] = 9
        self.assertIsNone(decode(bytes(bad), KEY))

    def test_sender_never_raises_and_emulates_outages(self):
        sender = IntentSender(9, KEY, link={"outages": [[40.0, 100.0]]})
        self.assertFalse(sender.send(self.intent(t_s=50.0)))
        self.assertEqual(sender.dropped, 1)
        sender.sock.close()
        self.assertFalse(sender.send(self.intent(t_s=10.0)))      # closed socket: counted, not raised
        self.assertEqual(sender.errors, 1)


class StationSourceTest(unittest.TestCase):
    def free_port(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()
        return port

    def test_self_report_becomes_an_own_robot_obstacle_in_the_world_frame(self):
        from team_station.intent import IntentSource
        from team_station.observations import WorldModel
        port = self.free_port()
        source = IntentSource("blue", KEY, port)
        sender = IntentSender(port, KEY)
        try:
            ok = Intent(10.0, 1, "TRANSPORT", 0.5, 0.4, 0.0, 0.01, frozenset(), 11.0)
            sender.send(ok)
            sender.sock.sendto(b"x" * SIZE, ("127.0.0.1", port))                       # garbage
            sender.send(Intent(9.0, 2, "TRANSPORT", 0.9, 0.9, 0.0, 0.01, frozenset(), 11.0))   # older: dropped
            time.sleep(0.05)
            world = WorldModel([source])
            world.update(10.2)
            obstacles = world.obstacles(10.2)
            self.assertEqual(len(obstacles), 1)
            self.assertAlmostEqual(obstacles[0].x, -0.5, places=2)            # blue team frame -> world
            self.assertAlmostEqual(obstacles[0].y, -0.4, places=2)
            self.assertEqual(source.counts, {"accepted": 1, "rejected": 1, "stale": 1})
            self.assertEqual(world.state(0.0, 0.0, 10.2), "unknown")           # a self-report never makes an area free
            self.assertEqual(source.latest(10.5)["phase"], "TRANSPORT")
        finally:
            source.close()
            sender.close()


class StationDeferralTest(unittest.TestCase):
    def setUp(self):
        from types import SimpleNamespace as NS
        from team_station.observations import Obstacle
        self.NS, self.Obstacle = NS, Obstacle
        self.own = Obstacle(0.6, 0.6, 0.21, "own_robot", 80.0)
        self.opp = Obstacle(0.7, 0.0, 0.21, "opponent_robot", 80.0)

    def source(self, clear_by, rx=80.0):
        return self.NS(last=self.NS(clear_by_s=clear_by), last_rx_s=rx)

    def test_own_robot_announcing_it_leaves_is_deferred_but_an_opponent_never_is(self):
        from team_station.intent import defer_own_robot
        blocking, deferred = defer_own_robot(self.source(86.0), 80.5, [self.own, self.opp], 89.0, 1.5)
        self.assertEqual(blocking, [self.opp])
        self.assertEqual(deferred, [self.own])

    def test_nothing_is_deferred_without_a_fresh_report_or_for_a_late_one(self):
        from team_station.intent import defer_own_robot
        for src, now in ((None, 80.5), (self.source(None), 80.5), (self.source(95.0), 80.5), (self.source(86.0), 85.0)):
            blocking, deferred = defer_own_robot(src, now, [self.own], 89.0, 1.5)
            self.assertEqual((blocking, deferred), ([self.own], []))
        self.assertEqual(defer_own_robot(self.source(86.0), 80.5, [self.own], 0.0, 1.5), ([self.own], []))


class StrategyWiringTest(unittest.TestCase):
    def stack(self, **coord):
        return CoordinatedStackStrategy(StrategyConfig(), quiet, StackPlanConfig(), CoordinationConfig(**coord))

    def test_objectives_follow_the_plan_and_know_their_corridors(self):
        s = self.stack()
        by = {o.oid: o for o in s.objectives}
        self.assertEqual(len(by), 5)
        self.assertIn("far", by["q_-0.465_back>wall_diag_back"].exposure)
        self.assertIn("near", by["q_-0.465_front>wall_diag_front"].exposure)
        self.assertIn("q_-1.080_back>wall_back", by["q_-0.465_back>wall_diag_back"].blocks)      # outer before diagonal
        self.assertTrue(all(o.legs == ("stack",) for o in s.objectives))

    def test_corridor_awareness_can_be_switched_off(self):
        s = self.stack(pami_coordination=False)
        self.assertTrue(all(not o.exposure for o in s.objectives))

    def test_full_strategy_cycles_have_three_stone_legs(self):
        f = CoordinatedFullStrategy(StrategyConfig(), quiet, PlanConfig(), CoordinationConfig())
        self.assertTrue(all(len(o.legs) == 3 and o.stones == 3 for o in f.objectives))

    def test_unknown_coordination_keys_are_refused(self):
        with self.assertRaises(ValueError):
            coordination_from({"coordination": {"time_managment": True}})

    def test_factory_builds_the_coordinated_strategies(self):
        from autonomy.config import strategy_factory_from
        for kind, cls in (("coordinated_stack", CoordinatedStackStrategy), ("coordinated_full", CoordinatedFullStrategy)):
            s = strategy_factory_from({"strategy_class": kind, "coordination": {"dynamic_objectives": False}})(StrategyConfig(), quiet)
            self.assertIsInstance(s, cls)
            self.assertFalse(s.coord.dynamic_objectives)


if __name__ == "__main__":
    unittest.main()

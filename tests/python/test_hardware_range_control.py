import math
import unittest
from hardware_lab.range_stack_strategy import RangeGate


class RangeGateTests(unittest.TestCase):
    def setUp(self):
        self.desc = {'id': 'front_range', 'position_m': [0, .055, -.15], 'rpy_rad': [0, 0, 0],
                     'min_range_m': .02, 'max_range_m': 3}
        self.gate = RangeGate('directional')

    def sample(self, seq, t, distance=.1, status='valid'):
        return {'id': 'front_range', 'sequence': seq, 'timestamp_s': t, 'available_at_s': t + .05,
                'distance_m': distance, 'status': status}

    def test_requires_fresh_distinct_consistent_samples(self):
        a, b = self.sample(1, .8), self.sample(2, .9, .099)
        self.assertIsNone(self.gate.update(1, [a], [self.desc], .1)[0])
        self.assertIsNone(self.gate.update(1, [a], [self.desc], .1)[0])
        self.assertAlmostEqual(self.gate.update(1, [b], [self.desc], .1)[0], .099)
        self.assertIsNone(self.gate.update(1.3, [], [self.desc], .1)[0])

    def test_bad_sample_clears_history(self):
        self.gate.update(1, [self.sample(1, .8), self.sample(2, .9)], [self.desc], .1)
        self.assertIsNone(self.gate.update(1, [self.sample(3, .95, .4)], [self.desc], .1)[0])
        self.assertIsNone(self.gate.update(1, [self.sample(4, .95, math.nan)], [self.desc], .1)[0])
        self.assertIsNone(self.gate.update(1, [self.sample(5, 1.2)], [self.desc], .1)[0])

    def test_delivery_can_be_newer_than_previous_command_clock(self):
        first = self.sample(1, .9)
        second = self.sample(2, .99)
        self.assertAlmostEqual(self.gate.update(1, [first, second], [self.desc], .1)[0], .1)

    def test_mount_is_checked(self):
        self.desc['rpy_rad'] = [0, .2, 0]
        self.assertIsNone(self.gate.update(1, [self.sample(1, .8), self.sample(2, .9)], [self.desc], .1)[0])

    def test_tof_projection(self):
        desc = dict(self.desc, id='front_tof', rows=4, columns=4, horizontal_fov_deg=45, vertical_fov_deg=45)
        radial = .1 * math.sqrt(1 + 2 * (.25 * math.tan(math.pi/8)) ** 2)
        def frame(seq, t):
            return {'id': 'front_tof', 'sequence': seq, 'timestamp_s': t, 'available_at_s': t+.05,
                    'rows': 4, 'columns': 4, 'distances_m': [radial]*16, 'statuses': ['valid']*16}
        gate = RangeGate('tof')
        self.assertAlmostEqual(gate.update(1, [frame(1, .8), frame(2, .9)], [desc], .1)[0], .1)


if __name__ == '__main__':
    unittest.main()

class RangeStrategyTests(unittest.TestCase):
    def test_missing_sensor_stops_then_aborts(self):
        from types import SimpleNamespace
        from autonomy.geometry import Pose2D
        from autonomy.strategy import StrategyConfig
        from hardware_lab.range_stack_strategy import RangeStackStrategy
        strategy = RangeStackStrategy(StrategyConfig(range_final_mode='directional'), lambda *a, **k: None)
        strategy.state = 'ALIGNMENT'
        strategy.substep = 2
        strategy.target = {'center': [.4, 0, .055]}
        context = SimpleNamespace(t=2., gripper=SimpleNamespace(action=None), hardware_descriptors=[],
                                  hardware_samples=[], estimate=SimpleNamespace(pose=Pose2D(0, 0, 0)))
        self.assertTrue(strategy.state_alignment(context).is_zero)
        self.assertEqual(strategy.state, 'ALIGNMENT')
        context.t = 3.1
        self.assertTrue(strategy.state_alignment(context).is_zero)
        self.assertIn(strategy.state, ('RETURN', 'TARGET_SELECTION'))
        self.assertEqual(strategy.result['first_failure']['kind'], 'perception')

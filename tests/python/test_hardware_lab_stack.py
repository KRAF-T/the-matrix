"""Focused checks for the optional experimental stack command and strategy."""
import unittest
from types import SimpleNamespace

from autonomy.config import load_run_config, strategy_factory_from
from autonomy.manipulation import GripperSequencer
from hardware_lab.stack_strategy import StackStrategy
from hardware_lab.stack_staged_v2_strategy import StagedStackV2Strategy
from hardware_lab.stack_clear_strategy import ClearStackStrategy


class FakeRobot:
    def __init__(self):
        self.commands = []
        self.height = 0.055

    def gripper(self, command):
        self.commands.append(command)

    def gripper_feedback(self):
        return SimpleNamespace(height_m=self.height, status='levage', holding=True)


class StackIntegrationTest(unittest.TestCase):
    def test_stack_command_requires_short_stroke(self):
        robot = FakeRobot()
        seq = GripperSequencer(robot)
        seq.issue('lift_stack', 0)
        self.assertFalse(seq.poll(0.1).done)
        robot.height = 0.065
        self.assertTrue(seq.poll(0.2).success)
        self.assertEqual(robot.commands, ['lift_stack'])

    def test_config_selects_experimental_strategy(self):
        config = load_run_config('hardware_lab/configs/stack_match.json')
        factory = strategy_factory_from(config)
        from autonomy.strategy import StrategyConfig
        strategy = factory(StrategyConfig(), lambda *args, **kwargs: None)
        self.assertIsInstance(strategy, StackStrategy)
        self.assertEqual(len(strategy.jobs), 1)


    def test_return_staging_does_not_reintroduce_quarry_turn(self):
        from autonomy.strategy import StrategyConfig
        strategy = StagedStackV2Strategy(StrategyConfig(), lambda *args, **kwargs: None)
        strategy.goto = lambda *args, **kwargs: (None, True)
        gripper = SimpleNamespace(issue=lambda *args: None)
        pose = SimpleNamespace(as_list=lambda: [0, 1.02, 0])
        context = SimpleNamespace(t=12.0, gripper=gripper, estimate=SimpleNamespace(pose=pose))
        strategy.state_return(context)
        self.assertTrue(strategy.stack_return_staged)
        self.assertEqual(strategy.substep, 2)


    def test_clear_return_turns_before_transit(self):
        from autonomy.strategy import StrategyConfig
        strategy = ClearStackStrategy(StrategyConfig(), lambda *args, **kwargs: None)
        seen = []
        strategy.goto = lambda ctx, goal, limits: (seen.append(goal) or None, True)
        pose = SimpleNamespace(x=0.73, y=0.50, as_list=lambda: [0.73, 0.50, 2.35])
        context = SimpleNamespace(t=12.0, gripper=SimpleNamespace(issue=lambda *args: None),
                                  estimate=SimpleNamespace(pose=pose))
        strategy.state_return(context)
        strategy.state_return(context)
        self.assertAlmostEqual(seen[0].x, 0.73)
        self.assertAlmostEqual(seen[0].y, 0.50)
        self.assertAlmostEqual(seen[1].y, 1.02)
        self.assertEqual(strategy.stack_return_phase, 3)


if __name__ == '__main__':
    unittest.main()

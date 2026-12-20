"""Experimental return: face away from the deposit before lateral travel."""
import math
from autonomy.full_match import FullMatchStrategy
from autonomy.geometry import Pose2D
from .stack_strategy import StackStrategy


class ClearStackStrategy(StackStrategy):
    def __init__(self, config, log, plan=None):
        super().__init__(config, log, plan)
        self.stack_return_phase = 0
        self.stack_turn_goal = None

    def state_return(self, ctx):
        if self.stack_return_phase == 0:
            ctx.gripper.issue('open', ctx.t)
            if self.result['release_done'] and self.jobs:
                self.taken[self.jobs[0].quarry] = 3  # assumed stack removed
            p = ctx.estimate.pose
            self.stack_turn_goal = Pose2D(p.x, p.y, math.pi)
            self.stack_return_phase = 1
            self.ctrl.goal = None
        if self.stack_return_phase == 1:
            cmd, done = self.goto(ctx, self.stack_turn_goal, self.normal)
            if done:
                self.stack_return_phase = 2
                self.ctrl.goal = None
                self._route = None
                self.log('stack_jaws_turned_away', t=ctx.t, pose=ctx.estimate.pose.as_list())
            return cmd
        if self.stack_return_phase == 2:
            cmd, done = self.goto(ctx, Pose2D(0.0, 1.02, math.pi), self.normal)
            if done:
                self.stack_return_phase = 3
                self.ctrl.goal = None
                self._route = None
            return cmd
        if self.stack_return_phase == 3:
            cmd, done = self.goto(ctx, Pose2D(0.0, 1.02, -math.pi / 2), self.normal)
            if done:
                self.stack_return_phase = 4
                self.substep = 2
                self.ctrl.goal = None
                self.log('stack_return_staged', t=ctx.t, pose=ctx.estimate.pose.as_list())
            return cmd
        return FullMatchStrategy.state_return(self, ctx)

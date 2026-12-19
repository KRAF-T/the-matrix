"""Stack strategy with a staging pose for heading before entering the arrival zone."""
import math
from autonomy.geometry import Pose2D
from .stack_strategy import StackStrategy


class StagedStackStrategy(StackStrategy):
    def __init__(self, config, log, plan=None):
        super().__init__(config, log, plan)
        self.stack_return_staged = False

    def state_return(self, ctx):
        if not self.stack_return_staged:
            # The stack transfer is assumed successful: clear the planned quarry,
            # rather than asking the simulator for its physical state.
            if self.result['release_done'] and self.jobs:
                self.taken[self.jobs[0].quarry] = 3
            staging = Pose2D(0.0, 1.02, -math.pi / 2)
            cmd, done = self.goto(ctx, staging, self.normal)
            if done:
                self.stack_return_staged = True
                self._route = None
                self.ctrl.goal = None
                self.log('stack_return_staged', t=ctx.t, pose=ctx.estimate.pose.as_list())
            return cmd
        return super().state_return(ctx)

"""Stack return with heading staging and no subsequent turn toward the quarry."""
from .stack_staged_strategy import StagedStackStrategy


class StagedStackV2Strategy(StagedStackStrategy):
    def __init__(self, config, log, plan=None):
        super().__init__(config, log, plan)
        self.stack_return_opened = False

    def state_return(self, ctx):
        if not self.stack_return_opened:
            ctx.gripper.issue('open', ctx.t)
            self.stack_return_opened = True
        was_staged = self.stack_return_staged
        command = super().state_return(ctx)
        if not was_staged and self.stack_return_staged:
            # Parent's quarry-clearing turn must not overwrite the heading already
            # acquired at the staging waypoint. Release has already opened jaws.
            self.substep = 2
        return command

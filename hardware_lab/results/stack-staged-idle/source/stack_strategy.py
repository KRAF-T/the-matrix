"""Experimental one-stack strategy, using visible stack pose and a level assumption.

The stack is assumed vertical with a bottom centre at level 1. No simulator truth
is passed to the controller; occluded or displaced stones may violate the assumption.
"""
from autonomy.full_match import FullMatchStrategy


class StackStrategy(FullMatchStrategy):
    def state_target_selection(self, ctx):
        command = super().state_target_selection(ctx)
        if self.state == 'APPROACH' and self.target is not None:
            self.target['level'] = 1
            self.target['center'][2] = 0.055
            ctx.gripper.issue('level1', ctx.t)
            self.log('stack_assumption', t=ctx.t, detail='vertical stack; lower centre at level 1')
        return command

    def _relative_stone(self, ctx):
        estimate = super()._relative_stone(ctx)
        if estimate is None:
            return None
        estimate = dict(estimate)
        estimate['center'] = estimate['center'].copy()
        estimate['center'][2] = 0.055
        estimate['top_level'] = 1
        estimate['level'] = 1
        return estimate

    def state_lift(self, ctx):
        if self.substep == 0:
            ctx.gripper.issue('lift_stack', ctx.t, timeout_s=4.0)
            self.substep = 1
            return None
        action = ctx.gripper.poll(ctx.t)
        if action is None or not action.done:
            return None
        if action.success:
            self.transition('TRANSPORT', ctx.t, 'bottom stone lifted 10 mm')
            return None
        self.retry('lift')
        if self.grasp_attempts >= self.cfg.max_grasp_attempts:
            self.fail(ctx.t, 'lift', action.detail)
            return None
        ctx.gripper.issue('open', ctx.t)
        self.align_iter = 0
        self.transition('ALIGNMENT', ctx.t, f'lift retry ({action.detail})')
        self.substep = 3
        return None

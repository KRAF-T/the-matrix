"""Experimental ToF handoff for the PR15 stack strategy, after visual alignment."""
from autonomy.control import BodyCommand
from autonomy.stack_match import StackMatchStrategy
from .range_stack_strategy import RangeGate


class V2RangeStackStrategy(StackMatchStrategy):
    def __init__(self, config, log, plan=None):
        super().__init__(config, log, plan)
        if config.range_final_mode != 'tof':
            raise ValueError('V2 final-range handoff supports ToF only; TF-Luna minimum is 0.2 m')
        self.gate = RangeGate('tof')
        self.range_wait_since = None

    def state_alignment(self, ctx):
        if self.substep != 2:
            self.range_wait_since = None
            return super().state_alignment(ctx)
        if ctx.gripper.action and not ctx.gripper.action.done:
            ctx.gripper.poll(ctx.t)
            return BodyCommand()
        desc = next((d for d in ctx.hardware_descriptors if d.get('id') == self.gate.sensor_id), {})
        try:
            mount = -float(desc['position_m'][2])
            expected = ctx.estimate.pose.to_local(*self.target['center'][:2])[0] - mount - .055
            value, mount = self.gate.update(ctx.t, ctx.hardware_samples, ctx.hardware_descriptors, expected)
            desired = self.cfg.grasp_distance_m - mount - .055 if mount is not None else None
            if desired is not None and (desired < float(desc['min_range_m']) + .003 or desired > float(desc['max_range_m'])):
                value = None
        except (KeyError, TypeError, ValueError, IndexError):
            value, desired = None, None
        if value is None:
            if self.range_wait_since is None:
                self.range_wait_since = ctx.t
                self.log('range_hold', t=ctx.t, sensor=self.gate.sensor_id)
            elif ctx.t - self.range_wait_since > 1.0:
                self.fail(ctx.t, 'perception', 'fresh consistent final range unavailable')
            return BodyCommand()
        self.range_wait_since = None
        error = value - desired
        self.log('range_control', t=ctx.t, sensor=self.gate.sensor_id, measured_m=value, expected_m=expected, desired_m=desired)
        if error < -.01:
            self.fail(ctx.t, 'perception', 'range indicates unexpected close obstacle')
            return BodyCommand()
        if error <= .004:
            self.transition('GRASP', ctx.t, 'range final approach complete')
            return BodyCommand()
        correction, _ = self.goto(ctx, self.final_goal, self.slow)
        return BodyCommand(vx=min(.04, max(.012, error*.7)), vy=max(-.02,min(.02,correction.vy)),
                           wz=max(-.15,min(.15,correction.wz)))

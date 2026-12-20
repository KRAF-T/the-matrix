"""Experimental TF-Luna coarse range gate; camera/odometry finish inside its blind zone."""
from autonomy.control import BodyCommand
from autonomy.stack_match import StackMatchStrategy
from .range_stack_strategy import RangeGate


class V2TFLunaStackStrategy(StackMatchStrategy):
    def __init__(self, config, log, plan=None):
        super().__init__(config, log, plan)
        if config.range_final_mode != 'tf_luna_coarse':
            raise ValueError('TF-Luna variant requires tf_luna_coarse')
        self.gate=RangeGate('directional')
        self.wait_since=None
        self.handoff=False

    def state_approach(self, ctx):
        desc=next((d for d in ctx.hardware_descriptors if d.get('id')=='front_range'),{})
        try:
            if float(desc['min_range_m']) < .2:
                raise ValueError('TF-Luna minimum must be at least 0.2m')
            mount=-float(desc['position_m'][2])
            predicted=ctx.estimate.pose.to_local(*self.target['center'][:2])[0]-mount-.055
            # Do not pretend TF-Luna can see at the 45 mm final stop distance.
            if predicted <= .23:
                if not self.handoff:
                    self.log('tfluna_handoff',t=ctx.t,predicted_m=predicted)
                    self.handoff=True
                self.wait_since=None
                return super().state_approach(ctx)
            self.handoff=False
            value,_=self.gate.update(ctx.t,ctx.hardware_samples,ctx.hardware_descriptors,predicted)
        except (KeyError,TypeError,ValueError,IndexError):
            value=None
        if value is None:
            if self.wait_since is None:
                self.wait_since=ctx.t
                self.log('tfluna_hold',t=ctx.t)
            elif ctx.t-self.wait_since > 1.0:
                self.fail(ctx.t,'perception','fresh consistent TF-Luna coarse range unavailable')
            return BodyCommand()
        self.wait_since=None
        self.log('tfluna_coarse',t=ctx.t,measured_m=value,predicted_m=predicted)
        return super().state_approach(ctx)

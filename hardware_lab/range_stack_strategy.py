"""Opt-in, conservative range handoff for the last part of stack approach."""
import math
import statistics
from collections import deque

from autonomy.control import BodyCommand
from .stack_clear_strategy import ClearStackStrategy


class RangeGate:
    def __init__(self, mode):
        if mode not in ('directional', 'tof'):
            raise ValueError('range mode must be directional or tof')
        self.mode = mode
        self.sensor_id = 'front_range' if mode == 'directional' else 'front_tof'
        self.last_sequence = -1
        self.readings = deque(maxlen=3)

    def update(self, now, samples, descriptors, expected):
        desc = next((d for d in descriptors if d.get('id') == self.sensor_id), None)
        try:
            pos, rpy = desc['position_m'], desc['rpy_rad']
            if len(pos) != 3 or len(rpy) != 3 or abs(float(pos[0])) > .005 or any(abs(float(v)) > .01 for v in rpy):
                return None, None
            mount = -float(pos[2])
            if not all(math.isfinite(float(v)) for v in list(pos) + list(rpy)) or not 0 <= mount <= .24:
                return None, None
            minimum, maximum = float(desc['min_range_m']), float(desc['max_range_m'])
        except (TypeError, KeyError, ValueError):
            return None, None
        for s in samples:
            if s.get('id') != self.sensor_id:
                continue
            try:
                seq, t = int(s['sequence']), float(s['timestamp_s'])
                available = float(s['available_at_s'])
                if seq <= self.last_sequence:
                    continue
                self.last_sequence = seq
                # The SDK returns samples only after availability. `now` comes from
                # the previous command, so the response can be one tick newer.
                if not all(math.isfinite(v) for v in (t, available)) or available < t or t > now + .05 or available > now + .1 or now - t > .3:
                    self.readings.clear()
                    continue
                if self.mode == 'directional':
                    value = float(s['distance_m']) if s['status'] == 'valid' else math.nan
                else:
                    rows, cols = int(s['rows']), int(s['columns'])
                    if rows < 2 or cols < 2 or rows != desc['rows'] or cols != desc['columns']:
                        raise ValueError('invalid depth map')
                    values = []
                    for row in {(rows - 1) // 2, rows // 2}:
                        for col in {(cols - 1) // 2, cols // 2}:
                            i = row * cols + col
                            if s['statuses'][i] != 'valid':
                                continue
                            x = (2 * (col + .5) / cols - 1) * math.tan(math.radians(desc['horizontal_fov_deg']) / 2)
                            y = (1 - 2 * (row + .5) / rows) * math.tan(math.radians(desc['vertical_fov_deg']) / 2)
                            values.append(float(s['distances_m'][i]) / math.sqrt(1 + x*x + y*y))
                    value = statistics.median(values) if len(values) >= 2 and max(values) - min(values) <= .02 else math.nan
                if not math.isfinite(value) or not minimum * .95 <= value <= maximum or abs(value - expected) > .06:
                    self.readings.clear()
                    continue
                self.readings.append((t, value))
            except (KeyError, TypeError, ValueError, IndexError, OverflowError):
                self.readings.clear()
        while self.readings and now - self.readings[0][0] > .3:
            self.readings.popleft()
        if len(self.readings) < 2:
            return None, mount
        # Latest measurement, with a two-sample consistency check, avoids median lag while moving.
        if abs(self.readings[-1][1] - self.readings[-2][1]) > .025:
            return None, mount
        return self.readings[-1][1], mount


class RangeStackStrategy(ClearStackStrategy):
    def __init__(self, config, log, plan=None):
        super().__init__(config, log, plan)
        self.gate = RangeGate(config.range_final_mode)
        self.range_wait_since = None

    def state_alignment(self, ctx):
        if self.substep != 2:
            self.range_wait_since = None
            return super().state_alignment(ctx)
        if ctx.gripper.action and not ctx.gripper.action.done:
            ctx.gripper.poll(ctx.t)
            return None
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
        return BodyCommand(vx=min(.04, max(.012, error * .7)), vy=max(-.02, min(.02, correction.vy)),
                           wz=max(-.15, min(.15, correction.wz)))

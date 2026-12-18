"""Conservative geometric association for non-unique stone markers."""


def select_stack_marker(detections, selected_height=None, height_tolerance=.03):
    """Select a visible marker in the nearest stack, or report no association.

    A previously chosen level can be referenced by a lower level only when its
    vertical separation is near an integer multiple of the known stone height.
    A rotationally ambiguous pose is usable for position only if the two translations
    agree within 5 mm. Repeated marker IDs do not identify stones. This association assumes
    an aligned stack and must not be used to infer visibility of the upper stone.
    """
    candidates = [d for d in detections if (not d.ambiguous or getattr(d, "position_spread_m", float("inf")) < .005)
                  and 0 < d.position_parent_m[0] < 1.5
                  and abs(d.position_parent_m[1]) < .25]
    if not candidates:
        return None
    nearest = min(d.position_parent_m[0] for d in candidates)
    nearby = [d for d in candidates if d.position_parent_m[0] < nearest + .08]
    if selected_height is None:
        return max(nearby, key=lambda d: d.position_parent_m[2]).position_parent_m
    matching = [d for d in nearby if abs(d.position_parent_m[2] - selected_height) < .04]
    if not matching:
        matching = [d for d in nearby
                    if abs((selected_height - d.position_parent_m[2])
                           - round((selected_height - d.position_parent_m[2]) / .11) * .11)
                    < height_tolerance]
    chosen = min(matching, key=lambda d: abs(d.position_parent_m[2] - selected_height), default=None)
    return (chosen.position_parent_m[0], chosen.position_parent_m[1], selected_height) if chosen else None


class ShortOcclusionTracker:
    """Propagate a recently observed target with odometry for a bounded interval.

    This assumes a stationary stack; it does not establish object identity or
    detect a stone displaced during occlusion. Use only at low speed and require
    fresh sensors independently.
    """
    def __init__(self, max_age_s=3.0, max_motion_m=.09):
        self.max_age_s, self.max_motion_m = max_age_s, max_motion_m
        self.observation = None

    def observe(self, target, pose, timestamp):
        from math import cos, sin
        x, y, z = target
        c, s = cos(pose.yaw), sin(pose.yaw)
        self.observation = (pose.x + c*x - s*y, pose.y + s*x + c*y,
                            z, pose.x, pose.y, timestamp)

    def predict(self, pose, timestamp):
        from math import cos, sin, hypot
        if self.observation is None:
            return None
        x, y, z, px, py, time = self.observation
        if timestamp < time or timestamp - time > self.max_age_s or hypot(pose.x - px, pose.y - py) > self.max_motion_m:
            return None
        dx, dy = x - pose.x, y - pose.y
        c, s = cos(pose.yaw), sin(pose.yaw)
        return (c*dx + s*dy, -s*dx + c*dy, z)

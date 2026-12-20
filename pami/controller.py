"""PAMI on-board logic, independent of the transport (unit-testable offline).

Behaviour agreed in PAMI-DOUVE-V1/INTEGRATION_SIMULATION.md:

* wait in the écurie; the team station chooses one of the prepared paths and sends it by radio;
* leave after the attack phase opens (85 s + margin), follow that path, never compute a detour;
* stop when the front rangefinder sees something closer than the stop threshold, resume on the same path after
  the way has been clear (beyond the resume threshold) for ``clear_time_s``;
* stop when the range data is stale or invalid; zero output from the end of the match.

Hypotheses that the hardware team has not decided are parameters (``PamiPolicy``), not hidden constants.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .paths import PATHS, START_POSES


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class PamiPolicy:
    release_time_s: float = 85.25          # departure after the attack phase opens, with a margin
    stop_threshold_m: float = 0.40         # from the sensor
    resume_threshold_m: float = 0.55
    clear_time_s: float = 0.5
    max_sample_age_s: float = 0.15
    no_return_is_clear: bool = True        # OPEN DECISION: what a TF-Luna "no return" frame means on hardware
    stop_before_end_s: float = 0.2         # zero output this long before 100 s
    yaw_rate_limit_rad_s: float = 3.0
    pivot_threshold_rad: float = 0.9       # turn in place above this angle to the lookahead point
    heading_gain: float = 3.0              # pivot only
    lookahead_m: float = 0.15
    goal_tolerance_m: float = 0.03
    approach_slowdown_m: float = 0.25
    min_speed_m_s: float = 0.08
    fallback_path_id: str | None = None    # path to use when no radio choice arrived (None: stay put)
    fallback_after_s: float = 86.0


@dataclass
class Odometry:
    """Dead reckoning from motor encoders, team frame.  Drifts: no absolute correction exists on the PAMI."""
    x: float
    y: float
    yaw: float
    metres_per_count: float
    track_m: float
    last_counts: tuple | None = None

    def update(self, counts):
        if self.last_counts is None:
            self.last_counts = counts
            return
        dl = (counts[0] - self.last_counts[0]) * self.metres_per_count
        dr = (counts[1] - self.last_counts[1]) * self.metres_per_count
        self.last_counts = counts
        ds, dyaw = (dl + dr) / 2, (dr - dl) / self.track_m
        mid = self.yaw + dyaw / 2
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.yaw = wrap(self.yaw + dyaw)


@dataclass
class Command:
    left_m_s: float
    right_m_s: float
    state: str
    reason: str = ""


@dataclass
class PamiController:
    ecurie: str
    profile: dict
    policy: PamiPolicy = field(default_factory=PamiPolicy)

    def __post_init__(self):
        geometry, encoder = self.profile["geometry"], self.profile["encoder"]
        self.track = float(geometry["wheel_track_m"])
        self.vmax = float(self.profile["drive"]["wheel_target_speed_limit_m_s"])
        counts_per_wheel_rev = float(encoder["motor_counts_per_revolution_x4"]) * float(encoder["gear_ratio"])
        mpc = math.pi * float(geometry["wheel_diameter_m"]) / counts_per_wheel_rev
        self.odometry = Odometry(*START_POSES[self.ecurie], metres_per_count=mpc, track_m=self.track)
        self.path = None
        self.path_received_s = None
        self.waypoint = 0
        self.state = "wait_path"
        self.last_range = None
        self.blocked = False
        self.clear_since = None
        self.events = []

    # ------------------------------------------------------------------ inputs
    def on_radio(self, message, now_s):
        """Return a reply payload for the station, or None."""
        payload = message.payload
        kind = payload.get("type")
        if kind == "path":
            path_id = payload.get("path_id")
            path = PATHS.get(path_id)
            if path is None or path.ecurie != self.ecurie:
                return {"type": "nack", "path_id": path_id, "reason": "unknown path for this écurie"}
            if self.state not in ("wait_path", "wait_release"):
                return {"type": "nack", "path_id": path_id, "reason": f"already {self.state}"}
            self.path, self.path_received_s, self.waypoint = path, now_s, 0
            self.state = "wait_release"
            self._event(now_s, "path", path_id)
            return {"type": "ack", "path_id": path_id}
        if kind == "abort":
            self.state = "aborted"
            self._event(now_s, "abort", payload.get("reason", ""))
            return {"type": "ack", "abort": True}
        return None

    def on_encoders(self, sample):
        self.odometry.update(sample.motor_counts)

    def on_range(self, sample):
        if self.last_range is None or sample.sequence > self.last_range.sequence:
            self.last_range = sample

    # ------------------------------------------------------------------ decision
    def step(self, now_s, match_duration_s=100.0):
        p = self.policy
        if now_s >= match_duration_s - p.stop_before_end_s:
            return self._halt("ended", "end of match")
        if self.state in ("aborted", "arrived"):
            return self._halt(self.state)
        if self.state == "wait_path":
            if p.fallback_path_id and now_s >= p.fallback_after_s and PATHS[p.fallback_path_id].ecurie == self.ecurie:
                self.path, self.waypoint, self.state = PATHS[p.fallback_path_id], 0, "wait_release"
                self._event(now_s, "fallback_path", p.fallback_path_id)
            else:
                return self._halt("wait_path")
        if self.state == "wait_release":
            if now_s < p.release_time_s:
                return self._halt("wait_release")
            self.state = "running"
            self._event(now_s, "release", self.path.path_id)
        # running
        safe, reason = self._safety(now_s)
        if not safe:
            return self._halt("running", reason)
        return self._follow(now_s)

    def _safety(self, now_s):
        p, r = self.policy, self.last_range
        if r is None or now_s - r.time_s > p.max_sample_age_s:
            self.clear_since = None
            return False, "range stale"
        if r.status in ("invalid",):
            self.clear_since = None
            return False, "range invalid"
        close = r.status == "below_min_range" or (r.status == "valid" and r.distance_m < p.stop_threshold_m)
        far = (r.status == "valid" and r.distance_m > p.resume_threshold_m) or (r.status == "no_return" and p.no_return_is_clear)
        if close:
            if not self.blocked:
                self._event(now_s, "obstacle_stop", f"{r.status} {r.distance_m}")
            self.blocked, self.clear_since = True, None
            return False, "obstacle"
        if self.blocked:
            if not far:
                self.clear_since = None
                return False, "obstacle (hysteresis)"
            self.clear_since = self.clear_since if self.clear_since is not None else r.time_s
            if now_s - self.clear_since < p.clear_time_s:
                return False, "waiting clear"
            self.blocked = False
            self._event(now_s, "resume", "")
        return True, ""

    def _follow(self, now_s):
        """Pure pursuit on the prepared polyline (start pose -> waypoints); pivot in place at sharp corners."""
        p, odo = self.policy, self.odometry
        points = (START_POSES[self.ecurie][:2], *self.path.waypoints)
        last_segment = len(points) - 2
        while True:                                   # advance past segments whose end has been passed
            (ax, ay), (bx, by) = points[self.waypoint], points[self.waypoint + 1]
            dx, dy = bx - ax, by - ay
            length = math.hypot(dx, dy)
            t = ((odo.x - ax) * dx + (odo.y - ay) * dy) / (length * length)
            if t < 1.0 or self.waypoint == last_segment:
                break
            self.waypoint += 1
        goal = points[-1]
        to_goal = math.hypot(goal[0] - odo.x, goal[1] - odo.y)
        if self.waypoint == last_segment and (to_goal <= p.goal_tolerance_m or t >= 1.0):
            self.state = "arrived"
            self._event(now_s, "arrived", self.path.douve)
            return self._halt("arrived")
        target = self._lookahead(points, self.waypoint, max(0.0, min(1.0, t)), p.lookahead_m)
        alpha = wrap(math.atan2(target[1] - odo.y, target[0] - odo.x) - odo.yaw)
        if abs(alpha) > p.pivot_threshold_rad:
            v, omega = 0.0, p.heading_gain * alpha
        else:
            v = self.path.cruise_m_s
            if to_goal < p.approach_slowdown_m and self.waypoint == last_segment:
                v = max(p.min_speed_m_s, v * to_goal / p.approach_slowdown_m)
            distance = max(1e-3, math.hypot(target[0] - odo.x, target[1] - odo.y))
            omega = 2.0 * v * math.sin(alpha) / distance
        omega = max(-p.yaw_rate_limit_rad_s, min(p.yaw_rate_limit_rad_s, omega))
        left, right = v - omega * self.track / 2, v + omega * self.track / 2
        scale = max(1.0, abs(left) / self.vmax, abs(right) / self.vmax)   # keep the curvature when saturating
        return Command(left / scale, right / scale, "running")

    @staticmethod
    def _lookahead(points, segment, t, distance):
        (ax, ay), (bx, by) = points[segment], points[segment + 1]
        x, y = ax + t * (bx - ax), ay + t * (by - ay)
        while True:
            bx, by = points[segment + 1]
            remaining = math.hypot(bx - x, by - y)
            if remaining >= distance or segment + 1 == len(points) - 1:
                if remaining <= 1e-9:
                    return bx, by
                f = min(1.0, distance / remaining)
                return x + f * (bx - x), y + f * (by - y)
            distance -= remaining
            x, y, segment = bx, by, segment + 1

    def _halt(self, state, reason=""):
        return Command(0.0, 0.0, state, reason)

    def _event(self, now_s, kind, detail):
        self.events.append({"t": round(now_s, 3), "event": kind, "detail": detail})

    def telemetry(self):
        o = self.odometry
        return {"type": "telemetry", "state": self.state, "path_id": self.path.path_id if self.path else None,
                "segment": self.waypoint, "odometry_team": [round(o.x, 3), round(o.y, 3), round(o.yaw, 3)],
                "blocked": self.blocked}

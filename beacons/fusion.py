"""Fusion of beacon observations with the robot's on-board estimate.

Shared by both architectures compared in DISTRIBUTED-PERCEPTION-001 (observations computed inline by the
controller, or received from the beacon computers), so that the comparison isolates the effect of the
distribution (rates, latency, losses), not a difference of fusion.

* Own-robot observations (``kind == "robot"`` and ``identity.team`` = our team, valid) are absolute pose fixes.  They are applied at their
  **acquisition time** (``StateEstimator.apply_absolute`` computes the innovation against the estimated pose at
  that instant and applies it to the current pose), after an age gate ``max_age_s``.
* The estimator rejects a fix outside its 3σ gate.  When the on-board estimate has drifted beyond its own σ
  (translational slip is invisible to the encoders and the gyro), every fix would then be rejected forever.
  ``relocalize`` re-acquires: if at least ``relocalize_min`` rejected fixes from the last ``relocalize_window_s``
  agree with each other (innovation spread below ``relocalize_spread_m``), their mean innovation is applied.
* Opponent robots (``kind == "robot"`` of the other team), stones and the other kinds are kept in ``world``
  (latest per ``identity.object_id``, stones per position) for the strategy; they are not used for the own pose.
* A beacon restart (new ``boot_id``) is logged; the receiver has already re-synchronised its sequence numbers.
* Beacon health (``heard``) gives, per beacon, the last batch time and state: a stale beacon is visible to the
  strategy instead of being silently trusted.
"""
from __future__ import annotations

import collections
import math
from dataclasses import dataclass

from autonomy.geometry import wrap
from match_sdk.frames import world_to_team, world_yaw_to_team


@dataclass
class FusionConfig:
    max_age_s: float = 0.5
    sigma_scale: float = 1.0          # inflate the beacon's own uncertainty (model mismatch margin)
    relocalize: bool = True
    relocalize_min: int = 4
    relocalize_window_s: float = 1.0
    relocalize_spread_m: float = 0.03
    relocalize_spread_rad: float = 0.06
    opponent_memory_s: float = 1.0


class BeaconFusion:
    def __init__(self, estimator, team, log, config: FusionConfig | None = None):
        self.estimator = estimator
        self.team = team
        self.log = log
        self.cfg = config or FusionConfig()
        self.counts = collections.Counter()
        self.last_fix_time = None
        self.heard = {}                 # beacon_id -> {"t", "state", "seq"}
        self.world = {}                 # identity key -> Observation (opponents, stones, ...), team frame
        self.rejected = collections.deque()
        self.ages = []
        self.relocalizations = 0

    # -- inputs ------------------------------------------------------------------------------------------------
    def on_batch(self, batch, now_s):
        self.counts["batches"] += 1
        previous = self.heard.get(batch.beacon_id)
        if previous is not None and previous.get("boot_id") != batch.boot_id:
            self.counts["beacon_restarts"] += 1
            self.log("beacon_restart", t=now_s, beacon=batch.beacon_id, boot_id=batch.boot_id,
                     previous=previous.get("boot_id"), boot_started_s=batch.boot_started_s)
        self.heard[batch.beacon_id] = {"t": now_s, "state": batch.status.state, "seq": batch.sequence,
                                       "boot_id": batch.boot_id, "last_frame_time_s": batch.status.last_frame_time_s}
        diag = batch.diag or {}
        self.log("beacon_batch", t=now_s, beacon=batch.beacon_id, seq=batch.sequence, state=batch.status.state,
                 n=len(batch.observations), analysed=batch.analysed.get("frames", 0), net_ms=diag.get("net_delay_ms"),
                 bytes=diag.get("bytes"), proc_ms=batch.status.processing_ms_last, pub_t=batch.publish_time_s,
                 frames=[batch.analysed.get("first_time_s"), batch.analysed.get("last_time_s")])
        self.on_observations(batch.observations, now_s, beacon_id=batch.beacon_id)

    def on_observations(self, observations, now_s, beacon_id=None):
        for o in sorted(observations, key=lambda o: o.acquisition_time_s):
            self.counts["obs:" + o.kind] += 1
            if o.kind == "robot" and o.team == self.team:
                self._own(o, now_s, beacon_id or o.source.get("camera_id"))
            elif o.valid:
                x, y, _ = world_to_team(o.position_m, self.team)
                object_id = o.identity.get("object_id")
                key = (o.kind, object_id) if object_id else (o.kind, round(x, 1), round(y, 1))
                self.world[key] = (o.acquisition_time_s, x, y, o)

    def _own(self, o, now_s, beacon_id):
        t = o.acquisition_time_s
        age = now_s - t
        common = {"t": now_s, "t_acq": t, "age": round(age, 4), "beacon": beacon_id}
        if not o.valid:
            self.counts["own_invalid"] += 1
            self.log("beacon_obs", **common, used=False, reason=o.validity, side_px=o.quality.get("side_px"))
            return
        self.ages.append(age)
        x, y, _ = world_to_team(o.position_m, self.team)
        yaw = world_yaw_to_team(o.yaw_rad, self.team) if o.yaw_rad is not None else None
        sxy, syaw = o.sigma_xy * self.cfg.sigma_scale, (o.sigma_yaw or 0.5) * self.cfg.sigma_scale
        common.update(x=x, y=y, yaw=yaw, sigma_xy=sxy, sigma_yaw=syaw, side_px=o.quality.get("side_px"))
        if age > self.cfg.max_age_s:
            self.counts["own_stale"] += 1
            self.log("beacon_obs", **common, used=False, reason="stale")
            return
        if yaw is None:
            past = self.estimator.pose_at(t)
            yaw, syaw = (past.yaw if past else 0.0), 10.0
        prior = self.estimator.pose_at(t)
        accepted = self.estimator.apply_absolute(t, x, y, yaw, sxy, syaw)
        reason = "accepted" if accepted else "gate"
        if accepted:
            self.counts["own_accepted"] += 1
            self.last_fix_time = t
            self.rejected.clear()
        else:
            self.counts["own_gated"] += 1
            if prior is not None and self.cfg.relocalize:
                self.rejected.append((t, x - prior.x, y - prior.y, wrap(yaw - prior.yaw), x, y, yaw, sxy, syaw))
                if self._relocalize(now_s):
                    reason = "relocalized"
        self.log("beacon_obs", **common, used=reason != "gate", reason=reason,
                 prior=None if prior is None else [prior.x, prior.y, prior.yaw])

    def _relocalize(self, now_s):
        cfg = self.cfg
        while self.rejected and self.rejected[0][0] < now_s - cfg.relocalize_window_s:
            self.rejected.popleft()
        if len(self.rejected) < cfg.relocalize_min:
            return False
        r = list(self.rejected)
        mx = sum(v[1] for v in r) / len(r)
        my = sum(v[2] for v in r) / len(r)
        myaw = math.atan2(sum(math.sin(v[3]) for v in r), sum(math.cos(v[3]) for v in r))
        spread = max(math.hypot(v[1] - mx, v[2] - my) for v in r)
        spread_yaw = max(abs(wrap(v[3] - myaw)) for v in r)
        if spread > cfg.relocalize_spread_m or spread_yaw > cfg.relocalize_spread_rad:
            return False
        last = r[-1]
        past = self.estimator.pose_at(last[0])
        if past is None:
            return False
        # Apply the agreed innovation as one fix taken at the last observation time, bypassing the gate.
        ok = self.estimator.apply_absolute(last[0], past.x + mx, past.y + my, wrap(past.yaw + myaw),
                                           max(v[7] for v in r), max(v[8] for v in r), gate_sigma=1e9)
        if ok:
            self.relocalizations += 1
            self.counts["own_relocalized"] += 1
            self.last_fix_time = last[0]
            self.log("beacon_relocalize", t=now_s, n=len(r), dx=mx, dy=my, dyaw=myaw, spread=spread)
            self.rejected.clear()
        return ok

    # -- queries -------------------------------------------------------------------------------------------------
    def opponents(self, now_s):
        return [(x, y) for (kind, *_), (t, x, y, o) in self.world.items()
                if kind == "robot" and o.team not in (None, self.team) and now_s - t <= self.cfg.opponent_memory_s]

    def summary(self):
        a = sorted(self.ages)
        q = (lambda f: round(a[min(len(a) - 1, int(f * len(a)))], 4)) if a else (lambda f: None)
        return {"counts": dict(self.counts), "relocalizations": self.relocalizations, "last_fix_time": self.last_fix_time,
                "own_age_s": {"p50": q(0.5), "p95": q(0.95), "max": q(1.0)}, "beacons": self.heard}

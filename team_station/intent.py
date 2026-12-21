"""The main robot's compact intent messages, as an observation source for the station.

The robot (``autonomy.coordination``) sends its own estimated pose, its phase and the time by which it will be out of the
PAMI corridors.  The station uses them in two ways, both conservative:

* the self-reported pose becomes an ``own_robot`` obstacle (identity ``robot-intent``) next to whatever the beacons
  see, so the robot stays visible to the path selection when the beacons are blind or late.  It is never used to
  declare a path free: the source has no coverage, and a missing message adds nothing;
* the last message is kept (``latest``) and written to the station log with each decision, so the team can see what the
  robot believed it was doing when a PAMI was sent or held.

Messages are authenticated (``autonomy.coordination.intent``), latest-wins, and a stale or out-of-order one is dropped.
"""
from __future__ import annotations

import socket

from autonomy.coordination.intent import SIZE, decode
from match_sdk.frames import team_to_world

from .observations import AnalysedObservation, NoCoverage


class IntentSource:
    name = "robot-intent"

    def __init__(self, team: str, key: bytes, port: int, host: str = "127.0.0.1", max_age_s: float = 1.0):
        self.team = team
        self.key = key
        self.max_age_s = max_age_s
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, int(port)))
        self.sock.setblocking(False)
        self.counts = {"accepted": 0, "rejected": 0, "stale": 0}
        self.last = None
        self.last_rx_s = None

    def poll(self, now_s):
        out = []
        while True:
            try:
                datagram, _ = self.sock.recvfrom(SIZE + 1)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                break
            intent = decode(datagram, self.key)
            if intent is None:
                self.counts["rejected"] += 1
                continue
            if self.last is not None and (intent.t_s < self.last.t_s):
                self.counts["stale"] += 1          # reordered or replayed: the newest message wins
                continue
            self.last, self.last_rx_s = intent, now_s
            self.counts["accepted"] += 1
            wx, wy, _ = team_to_world((intent.x, intent.y, intent.yaw), self.team)
            out.append(AnalysedObservation("own_robot", wx, wy, intent.t_s, self.name, identity="robot-intent",
                                           sigma_m=intent.sigma_xy_m))
        return out

    def coverage(self):
        return NoCoverage()

    def latest(self, now_s):
        """The last intent and its age (``None`` before the first message)."""
        if self.last is None:
            return None
        return {**self.last.as_dict(), "age_s": round(now_s - self.last.t_s, 2)}

    def describe(self, now_s):
        return {"source": self.name, **self.counts, "latest": self.latest(now_s)}

    def close(self):
        self.sock.close()


def defer_own_robot(source, now_s, obstacles, limit_s, max_age_s):
    """Split ``obstacles`` into (blocking, deferred).

    Our own robot is *deferred* (not treated as blocking a PAMI path) only when a fresh, authentic intent message says it
    will be out of the way by ``limit_s`` at the latest: a PAMI that finds it on its path stops 0.40 m before it and resumes
    when it leaves.  No message, an old one, an unknown or late clear time: nothing is deferred, so a missing report never
    frees a path.  Obstacles of any other kind are never deferred.
    """
    last = None if source is None else source.last
    if (last is None or limit_s <= 0 or now_s - source.last_rx_s > max_age_s or last.clear_by_s is None
            or last.clear_by_s > limit_s):
        return list(obstacles), []
    return [o for o in obstacles if o.label != "own_robot"], [o for o in obstacles if o.label == "own_robot"]

"""Compact robot -> station message: what the main robot is doing and when it will be out of the PAMI corridors.

Design constraints: small (one UDP datagram of 29 bytes, so it survives a saturated link), latest-state semantics (a
lost message is replaced by the next one, nothing to retransmit), authenticated (truncated HMAC-SHA256 with the
team's key, so a stray packet cannot move the station's picture of the table), no ground truth (the pose is the
robot's own estimate) and a version byte.  The robot never waits for the station: ``IntentSender.send`` never blocks
and never raises; PAMIs do not depend on it at all (they keep their on-board plan).

Layout (little endian, 21 bytes of payload + 8 bytes of MAC)::

    B  magic 0x49        B  version (1)         B  seq (wraps)        B  phase code
    H  match time, 0.1 s h  x, cm (team frame)  h  y, cm              h  yaw, 0.01 rad
    B  sigma_xy, cm      B  corridor mask       H  clear_by, 0.1 s    B  objective index
    B  flags             B  reserved            H  reserved
"""
from __future__ import annotations

import hashlib
import hmac
import random
import socket
import struct
from dataclasses import dataclass

MAGIC, VERSION = 0x49, 1
FORMAT = "<BBBBHhhhBBHBBBH"
PAYLOAD = struct.calcsize(FORMAT)
MAC_BYTES = 8
SIZE = PAYLOAD + MAC_BYTES
UNKNOWN_S = 0xFFFF
PHASES = ("INIT", "DEPARTURE", "TARGET_SELECTION", "APPROACH", "ALIGNMENT", "GRASP", "LIFT", "TRANSPORT", "RELEASE",
          "RETURN", "SAFE_STOP", "OBSTACLE_WAIT", "SENSOR_WAIT", "LOCALIZATION_RECOVERY", "ABORT")
CORRIDOR_BITS = {"far": 1, "near": 2}
FLAG_CARRYING, FLAG_HOLD, FLAG_PLAN_FINAL, FLAG_STUCK = 1, 2, 4, 8


@dataclass(frozen=True)
class Intent:
    t_s: float
    seq: int
    phase: str
    x: float
    y: float
    yaw: float
    sigma_xy_m: float
    corridors: frozenset            # corridors the robot is in or will still use
    clear_by_s: float | None        # match time by which it will have left them (None: unknown)
    objective: int = 255            # cycle index, 255 = none
    carrying: bool = False
    hold: bool = False
    plan_final: bool = False        # nothing more will be started: the clear time is firm
    stuck: bool = False             # commanded motion produces none (slip, jam): the clear time is not a promise

    def as_dict(self):
        return {"t": self.t_s, "seq": self.seq, "phase": self.phase, "xy": [round(self.x, 3), round(self.y, 3)],
                "yaw": round(self.yaw, 3), "sigma_xy": self.sigma_xy_m, "corridors": sorted(self.corridors),
                "clear_by": self.clear_by_s, "objective": self.objective, "carrying": self.carrying,
                "hold": self.hold, "plan_final": self.plan_final, "stuck": self.stuck}


def _mac(key: bytes, payload: bytes) -> bytes:
    return hmac.new(key, payload, hashlib.sha256).digest()[:MAC_BYTES]


def _clamp(v, lo, hi):
    return max(lo, min(hi, int(round(v))))


def encode(intent: Intent, key: bytes) -> bytes:
    mask = sum(CORRIDOR_BITS[c] for c in intent.corridors)
    flags = (FLAG_CARRYING if intent.carrying else 0) | (FLAG_HOLD if intent.hold else 0) | \
            (FLAG_PLAN_FINAL if intent.plan_final else 0) | (FLAG_STUCK if intent.stuck else 0)
    clear = UNKNOWN_S if intent.clear_by_s is None else _clamp(intent.clear_by_s * 10, 0, UNKNOWN_S - 1)
    phase = PHASES.index(intent.phase) if intent.phase in PHASES else 255
    payload = struct.pack(FORMAT, MAGIC, VERSION, intent.seq & 0xFF, phase, _clamp(intent.t_s * 10, 0, 65535),
                          _clamp(intent.x * 100, -32768, 32767), _clamp(intent.y * 100, -32768, 32767),
                          _clamp(intent.yaw * 100, -32768, 32767), _clamp(intent.sigma_xy_m * 100, 0, 255), mask, clear,
                          intent.objective & 0xFF, flags, 0, 0)
    return payload + _mac(key, payload)


def decode(datagram: bytes, key: bytes) -> Intent | None:
    """None for anything that is not a valid, authentic, current-version message."""
    if len(datagram) != SIZE:
        return None
    payload, mac = datagram[:PAYLOAD], datagram[PAYLOAD:]
    if not hmac.compare_digest(mac, _mac(key, payload)):
        return None
    (magic, version, seq, phase, t, x, y, yaw, sigma, mask, clear, objective, flags, _m, _r) = struct.unpack(FORMAT, payload)
    if magic != MAGIC or version != VERSION:
        return None
    return Intent(t / 10.0, seq, PHASES[phase] if phase < len(PHASES) else "?", x / 100.0, y / 100.0, yaw / 100.0,
                  sigma / 100.0, frozenset(n for n, b in CORRIDOR_BITS.items() if mask & b),
                  None if clear == UNKNOWN_S else clear / 10.0, objective,
                  bool(flags & FLAG_CARRYING), bool(flags & FLAG_HOLD), bool(flags & FLAG_PLAN_FINAL), bool(flags & FLAG_STUCK))


class IntentSender:
    """Fire-and-forget UDP sender with an optional emulated lossy link (scenario ``coordination.intent_link``):
    ``loss`` (probability), ``outages`` ([[start_s, end_s], ...] in match time)."""

    def __init__(self, port: int, key: bytes, host="127.0.0.1", link: dict | None = None, seed: int = 1):
        self.addr = (host, int(port))
        self.key = key
        self.link = link or {}
        self.rng = random.Random(seed)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sent = self.dropped = self.errors = 0
        self._seq = 0

    def send(self, intent: Intent) -> bool:
        t = intent.t_s
        if any(a <= t < b for a, b in self.link.get("outages", [])) or self.rng.random() < self.link.get("loss", 0.0):
            self.dropped += 1
            return False
        try:
            self.sock.sendto(encode(intent, self.key), self.addr)
            self.sent += 1
            return True
        except OSError:
            self.errors += 1
            return False

    def next_seq(self):
        self._seq = (self._seq + 1) & 0xFF
        return self._seq

    def close(self):
        self.sock.close()

    def summary(self):
        return {"sent": self.sent, "dropped_by_link": self.dropped, "errors": self.errors}

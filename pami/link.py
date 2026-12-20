"""Loopback links to the simulator for the PAMI programs and the team station (newline JSON, request/response).

Only measured or communicated data crosses these links: motor encoder counts, front range samples, radio
messages and the match clock.  No pose, no ground truth.  A future hardware backend would provide the same
methods (motor driver + encoder ISR + TF-Luna UART + radio).
"""
from __future__ import annotations

import json
import math
import os
import socket
from dataclasses import dataclass, field


@dataclass(frozen=True)
class MatchClock:
    time_s: float
    started: bool
    ended: bool
    lifecycle: str
    attack_phase_start_s: float = 85.0
    match_duration_s: float = 100.0

    @staticmethod
    def from_reply(reply):
        return MatchClock(float(reply["time_s"]), bool(reply["started"]), bool(reply["ended"]), str(reply["lifecycle"]),
                          float(reply.get("attack_phase_start_s", 85.0)), float(reply.get("match_duration_s", 100.0)))


@dataclass(frozen=True)
class MotorEncoderSample:
    """Cumulative x4 counts of each motor shaft (before the gearbox).  ``wheel_ids`` = ("left", "right")."""
    sequence: int
    time_s: float
    motor_counts: tuple


@dataclass(frozen=True)
class RangeSample:
    """TF-Luna sample.  ``status``: valid | no_return | below_min_range | invalid.  ``distance_m`` only if valid."""
    sequence: int
    time_s: float
    status: str
    distance_m: float | None


@dataclass(frozen=True)
class RadioMessage:
    sender: str
    sent_time_s: float
    received_time_s: float
    payload: dict


@dataclass
class Samples:
    clock: MatchClock
    encoders: list = field(default_factory=list)
    ranges: list = field(default_factory=list)
    radio: list = field(default_factory=list)


def _radio(items):
    return [RadioMessage(str(m["from"]), float(m["sent_time_s"]), float(m["received_time_s"]), m.get("payload") or {})
            for m in items]


class JsonLink:
    def __init__(self, port, host="127.0.0.1", timeout=5.0):
        if host not in ("127.0.0.1", "localhost", "::1"):
            raise ValueError("only loopback simulator links are supported")
        self.socket = socket.create_connection((host, port), timeout)
        self.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.stream = self.socket.makefile("rb")

    def request(self, action, **values):
        self.socket.sendall(json.dumps({"action": action, **values}, allow_nan=False).encode() + b"\n")
        line = self.stream.readline(1_000_001)
        if not line.endswith(b"\n"):
            raise ConnectionError("simulator closed the link")
        reply = json.loads(line)
        if not reply.get("ok"):
            raise RuntimeError(reply.get("error", "refused"))
        return reply

    def close(self):
        try:
            self.stream.close()
        finally:
            self.socket.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class PamiLink(JsonLink):
    """One PAMI.  Port from ``MATRIX_PAMI_PORT`` when not given."""

    def __init__(self, port=None, **kw):
        super().__init__(int(port or os.environ.get("MATRIX_PAMI_PORT", 8780)), **kw)
        hello = self.request("hello")
        self.pami_id = hello["pami_id"]
        self.team = hello["team"]
        self.ecurie = hello["ecurie"]
        self.profile = hello["profile"]
        self.session_id = hello["session_id"]

    def status(self):
        return MatchClock.from_reply(self.request("status"))

    def wheels(self, left_m_s, right_m_s):
        """Target tangential speed of each wheel, m/s.  Expires after the profile's command watchdog (sim time)."""
        if not (math.isfinite(left_m_s) and math.isfinite(right_m_s)):
            raise ValueError("wheel speeds must be finite")
        return MatchClock.from_reply(self.request("wheels", left=float(left_m_s), right=float(right_m_s)))

    def stop(self):
        try:
            return MatchClock.from_reply(self.request("stop"))
        except RuntimeError:          # before the start or after the end: motors are already off
            return None

    def samples(self):
        reply = self.request("samples")
        return Samples(MatchClock.from_reply(reply),
                       [MotorEncoderSample(int(e["metadata"]["sequence"]), float(e["metadata"]["acquisition_time_s"]),
                                           tuple(int(c) for c in e["motor_counts"])) for e in reply["encoders"]],
                       [RangeSample(int(r["metadata"]["sequence"]), float(r["metadata"]["acquisition_time_s"]),
                                    str(r["status"]), None if r["distance_m"] is None else float(r["distance_m"]))
                        for r in reply["ranges"]],
                       _radio(reply["radio"]))

    def radio_send(self, payload):
        return self.request("radio_send", payload=payload)


class StationLink(JsonLink):
    """Team station radio + clock.  Camera images come from ``station_frames`` on a separate port."""

    def __init__(self, port=None, **kw):
        super().__init__(int(port or os.environ.get("MATRIX_STATION_PORT", 8790)), **kw)
        hello = self.request("hello")
        self.team = hello["team"]
        self.pamis = {p["id"]: p["ecurie"] for p in hello["pamis"]}
        self.camera_ids = tuple(hello["cameras"])
        self.session_id = hello["session_id"]

    def calibrations(self):
        from sensor_foundations.contracts import CameraCalibration, from_json
        reply = self.request("calibrations")
        return {name: from_json(CameraCalibration, json.dumps(value)) for name, value in reply["calibrations"].items()}

    def status(self):
        return MatchClock.from_reply(self.request("status"))

    def radio_send(self, to, payload):
        return self.request("radio_send", to=to, payload=payload)

    def samples(self):
        reply = self.request("samples")
        return Samples(MatchClock.from_reply(reply), radio=_radio(reply["radio"]))


def station_frames(port=None, timeout=5.0):
    """Iterator of ``camera_stream.Frame`` groups of the team's fixed cameras (latest-frame delivery)."""
    from camera_stream import frames
    return frames(int(port or os.environ.get("MATRIX_STATION_CAMERA_PORT", 8791)), timeout=timeout)

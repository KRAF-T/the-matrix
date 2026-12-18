"""Restricted robot interface handed to the autonomous controller.

The controller never receives the raw ``SimulationConnection``.  This facade
exposes only what a physical robot would have: actuation (drive, gripper), the
match clock / start signal, and actuator feedback.  Evaluation and camera-truth
requests are refused here *and* the evaluation channel is opened elsewhere
(``autonomy.evaluation``), so a programming mistake fails loudly instead of
silently leaking ground truth.
"""
from __future__ import annotations

from dataclasses import dataclass

from sensor_foundations.contracts import RobotCommand

FORBIDDEN_ACTIONS = frozenset({"evaluation", "camera_truth", "recording_mode", "recording_barrier"})
ALLOWED_ACTIONS = frozenset({"start", "drive", "stop", "gripper", "status", "clock_sync"})
FORBIDDEN_RESPONSE_KEYS = frozenset({"odometry", "evaluation", "camera_truth"})


class GroundTruthAccessError(RuntimeError):
    pass


@dataclass(frozen=True)
class MatchClock:
    time_s: float
    started: bool
    ended: bool


@dataclass(frozen=True)
class GripperFeedback:
    """Actuator feedback.  See docs/perception-driven-match.md for provenance.

    * ``height_m`` / ``target_height_m``: lift position.  Physical equivalent: a
      lift encoder or potentiometer (realistic).
    * ``status``: jaw state machine text from the simulator.  ``mors bloqués`` /
      ``levage bloqué`` correspond to motor stall / current sensing (realistic).
    * ``holding``: **simulated abstraction**.  The simulator attaches the stone
      when its geometric tolerance test passes.  A real robot needs a presence
      sensor (IR/ToF between the jaws, limit switch on the pads, or jaw-closure
      position vs. the 160 mm contact width) to reproduce it.
    """
    height_m: float
    target_height_m: float
    status: str
    holding: bool


class RobotInterface:
    def __init__(self, connection):
        self._connection = connection
        self.requests = 0
        self.errors = 0
        self.last_clock: MatchClock | None = None
        self.last_gripper: GripperFeedback | None = None

    def _request(self, action, **values):
        if action in FORBIDDEN_ACTIONS or action not in ALLOWED_ACTIONS:
            raise GroundTruthAccessError(f"action {action!r} is not available to the autonomous controller")
        self.requests += 1
        try:
            result = self._connection.request(action, **values)
        except RuntimeError:
            self.errors += 1
            raise
        leaked = FORBIDDEN_RESPONSE_KEYS & set(result)
        if leaked:
            raise GroundTruthAccessError(f"simulator response leaked {sorted(leaked)}")
        self.last_clock = MatchClock(float(result.get("time", 0.0)), bool(result.get("started")), bool(result.get("ended")))
        g = result.get("gripper") or {}
        self.last_gripper = GripperFeedback(float(g.get("height", 0.0)), float(g.get("target_height", 0.0)),
                                            str(g.get("status", "")), bool(g.get("holding", False)))
        return result

    def start(self):
        self._request("start")

    def drive(self, forward, right, turn):
        self._request("drive", forward=float(forward), right=float(right), turn=float(turn))

    def send(self, command: RobotCommand):
        self.drive(command.forward, command.right, command.turn)
        if command.gripper is not None:
            self.gripper(command.gripper)

    def stop(self):
        self._request("stop")

    def gripper(self, command: str):
        self._request("gripper", command=command)

    def status(self) -> MatchClock:
        self._request("status")
        return self.last_clock

    def gripper_feedback(self) -> GripperFeedback | None:
        return self.last_gripper

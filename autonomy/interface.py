"""Controller-facing facade over the public ``match_sdk.MatchRobot``.

The controller only ever talks to the SDK: actuation (drive, gripper), the
match clock / start signal, and actuator feedback.  The raw simulator
connection is never reachable from here; the evaluation channel is opened
elsewhere (``autonomy.evaluation``) so a programming mistake fails loudly
instead of silently leaking ground truth.
"""
from __future__ import annotations

from dataclasses import dataclass

from sensor_foundations.contracts import RobotCommand
from match_sdk import MatchRobot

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
    def __init__(self, robot: MatchRobot):
        self._robot = robot
        self.requests = 0
        self.errors = 0
        self.last_clock: MatchClock | None = None
        self.last_gripper: GripperFeedback | None = None

    def _call(self, method, *args, **kwargs):
        self.requests += 1
        try:
            status = method(*args, **kwargs)
        except RuntimeError:
            self.errors += 1
            raise
        leaked = FORBIDDEN_RESPONSE_KEYS & set(status.raw)
        if leaked:
            raise GroundTruthAccessError(f"simulator response leaked {sorted(leaked)}")
        self.last_clock = MatchClock(status.time_s, status.started, status.ended)
        g = status.gripper
        self.last_gripper = GripperFeedback(g.height_m, g.target_height_m, g.status, g.holding)
        return status

    def start(self):
        self._call(self._robot.ready)

    def wait_started(self, timeout=60.0):
        """Block (wall clock) until both controllers are ready and the clock runs."""
        status = self._robot.wait_started(timeout=timeout)
        self._call(lambda: status)

    def drive(self, forward, right, turn):
        self._call(self._robot.drive, float(forward), float(right), float(turn))

    def send(self, command: RobotCommand):
        self.drive(command.forward, command.right, command.turn)
        if command.gripper is not None:
            self.gripper(command.gripper)

    def stop(self):
        self._call(self._robot.stop)

    def gripper(self, command: str):
        self._call(self._robot.gripper, command)

    def status(self) -> MatchClock:
        self._call(self._robot.status)
        return self.last_clock

    def clock_offset(self):
        """(offset_s, bound_s): this process's monotonic clock minus the simulator's (SDK ``clock_offset``)."""
        return self._robot.clock_offset()

    def transport_timing(self):
        return self._robot.transport_timing()

    def gripper_feedback(self) -> GripperFeedback | None:
        return self.last_gripper

    def experimental_hardware_samples(self):
        return self._robot.experimental_hardware_samples()

"""Gripper sequencing with explicit actuator feedback.

Grasp success can be decided by two sources (``GraspPolicy``):

* ``simulated_holding``: the simulator's ``holding`` flag (perfect, simulated
  abstraction; a hardware presence sensor is needed to reproduce it).
* ``jaw_and_vision``: jaw status must report a grasp/no-stall and the stack must
  visibly lose its top stone after backing off (checked by the strategy).
  This path uses only signals that a physical robot can produce.

Both are logged; the strategy records any disagreement.
"""
from __future__ import annotations

from dataclasses import dataclass

LEVEL_HEIGHTS = {"level1": 0.055, "level2": 0.165, "level3": 0.275, "lift": 0.2825, "lift_stack": 0.065}
GRASPED = "pierre saisie"
NO_STONE = "aucune pierre alignée"
JAWS_BLOCKED = "mors bloqués"
LIFT_BLOCKED = "levage bloqué"
MOVE_BLOCKED = "déplacement bloqué"


@dataclass
class GripperAction:
    command: str
    issued_at: float
    timeout_s: float
    done: bool = False
    success: bool = False
    detail: str = ""


class GripperSequencer:
    def __init__(self, robot, height_tolerance_m=0.002):
        self.robot = robot
        self.tol = height_tolerance_m
        self.action: GripperAction | None = None
        self.history: list[dict] = []

    def issue(self, command: str, now: float, timeout_s: float = 4.0):
        self.robot.gripper(command)
        self.action = GripperAction(command, now, timeout_s)
        self.history.append({"t": now, "command": command})
        return self.action

    def poll(self, now: float) -> GripperAction:
        a = self.action
        if a is None or a.done:
            return a
        fb = self.robot.gripper_feedback()
        if fb is None:
            return a
        elapsed = now - a.issued_at
        if a.command in LEVEL_HEIGHTS:
            if abs(fb.height_m - LEVEL_HEIGHTS[a.command]) <= self.tol:
                a.done, a.success, a.detail = True, True, fb.status
            elif fb.status in (LIFT_BLOCKED, JAWS_BLOCKED) and elapsed > 0.3:
                a.done, a.success, a.detail = True, False, fb.status
        elif a.command == "close":
            if fb.status == GRASPED or fb.holding:
                a.done, a.success, a.detail = True, True, fb.status
            elif fb.status in (NO_STONE, JAWS_BLOCKED) and elapsed > 0.05:
                a.done, a.success, a.detail = True, False, fb.status
        elif a.command == "open":
            if elapsed >= 0.4 and not fb.holding:
                a.done, a.success, a.detail = True, True, fb.status
        if not a.done and elapsed > a.timeout_s:
            a.done, a.success, a.detail = True, False, f"timeout ({fb.status})"
        if a.done:
            self.history.append({"t": now, "command": a.command, "success": a.success, "detail": a.detail,
                                 "height": fb.height_m, "holding": fb.holding})
        return a

"""Maneuvers of the bench, with the motion limits the strategies use for them (team frame, metres/radians)."""
from __future__ import annotations

import math

from autonomy.geometry import Pose2D

from .plant import Maneuver

# Limit sets (autonomy/strategy.py and autonomy/stack_match.py defaults)
TRAVEL = dict(max_speed=1.2, accel=2.5, max_turn=2.5, turn_accel=6.0, k_pos=5.0, k_yaw=2.5,
              pos_tolerance=0.01, yaw_tolerance=0.02, settle_s=0.15)
CARRY = dict(max_speed=1.2, accel=1.8, max_turn=1.5, turn_accel=3.0, k_pos=4.0, k_yaw=2.5,
             pos_tolerance=0.006, yaw_tolerance=0.01, settle_s=0.2)
PRECISE = dict(max_speed=0.15, max_turn=1.0, accel=0.4, pos_tolerance=0.004, yaw_tolerance=0.01, settle_s=0.2)
SLOW = dict(max_speed=0.06, max_turn=0.3, accel=0.3, pos_tolerance=0.0015, yaw_tolerance=0.006, min_speed=0.008,
            min_turn=0.03, settle_s=0.25, k_pos=1.5, k_yaw=2.0)
NORMAL = dict(max_speed=0.30, max_turn=1.2, accel=0.5, turn_accel=3.0, k_pos=2.0, k_yaw=2.5,
              pos_tolerance=0.01, yaw_tolerance=0.02, settle_s=0.15)

O = Pose2D(0.0, 0.0, 0.0)

MANEUVERS = [
    Maneuver("short_position", O, Pose2D(0.05, 0.02, 0.0), PRECISE, timeout_s=6.0),
    Maneuver("long_position", O, Pose2D(1.5, 0.3, 0.0), TRAVEL, timeout_s=8.0),
    Maneuver("lateral", O, Pose2D(0.0, 0.40, 0.0), NORMAL, timeout_s=8.0),
    Maneuver("rotation", O, Pose2D(0.0, 0.0, math.pi / 2), TRAVEL, timeout_s=6.0),
    Maneuver("mecanum_combined", O, Pose2D(0.6, -0.5, 2.1), TRAVEL, timeout_s=8.0),
    Maneuver("precise_approach", O, Pose2D(0.25, 0.01, 0.02), SLOW, timeout_s=14.0),
    Maneuver("drop_pose", O, Pose2D(0.30, -0.04, 0.05), PRECISE, timeout_s=8.0),
    Maneuver("stack_transport", O, Pose2D(0.9, 0.35, 0.6), CARRY, payload=True, timeout_s=8.0),
]

RATES_HZ = (8, 15, 30, 60)

"""Right-handed, centre-origin field frames in metres and radians.

World axes use the sensor-foundations convention: +X is Godot -Z, +Y is
Godot -X, +Z is up. Yellow team coordinates coincide with world coordinates;
blue coordinates are rotated by pi about +Z. This is a rotation, not a mirror.
"""
import math


def _check_team(team):
    if team not in ('yellow', 'blue'):
        raise ValueError('team must be yellow or blue')


def team_to_world(point, team):
    _check_team(team)
    x, y, z = point
    return (x, y, z) if team == 'yellow' else (-x, -y, z)


def world_to_team(point, team):
    return team_to_world(point, team)


def _normalize(yaw):
    return math.atan2(math.sin(yaw), math.cos(yaw))


def team_yaw_to_world(yaw, team):
    _check_team(team)
    return _normalize(yaw + (math.pi if team == 'blue' else 0.0))


def world_yaw_to_team(yaw, team):
    _check_team(team)
    return _normalize(yaw - (math.pi if team == 'blue' else 0.0))

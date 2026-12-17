"""Right-handed SI frame transformations, with Godot conversions at the edge."""
from math import cos, sin


def godot_to_robot_vector(v):
    """Godot (+X right,+Y up,-Z forward) to robot (+X forward,+Y left,+Z up)."""
    x, y, z = v
    return (-z, -x, y)


def robot_to_godot_vector(v):
    x, y, z = v
    return (-y, z, -x)


def camera_optical_to_godot_vector(v):
    """Optical (+X right,+Y down,+Z forward) to Godot camera-local axes."""
    x, y, z = v
    return (x, -y, -z)


def godot_to_camera_optical_vector(v):
    return camera_optical_to_godot_vector(v)


def transform_xy(point, translation, yaw):
    """Transform a local 3-D point into a parent frame using yaw about +Z."""
    x, y, z = point
    c, s = cos(yaw), sin(yaw)
    return (c*x-s*y+translation[0], s*x+c*y+translation[1], z+translation[2])


def inverse_transform_xy(point, translation, yaw):
    x, y, z = (point[i]-translation[i] for i in range(3))
    c, s = cos(yaw), sin(yaw)
    return (c*x+s*y, -s*x+c*y, z)


def transform_point(point, rotation, translation):
    """Apply a 3x3 row-major rotation and translation to a 3-D point."""
    return tuple(sum(rotation[i][j] * point[j] for j in range(3)) + translation[i]
                 for i in range(3))


def inverse_transform_point(point, rotation, translation):
    """Invert a rigid transform; rotation must be orthonormal."""
    delta = tuple(point[i] - translation[i] for i in range(3))
    return tuple(sum(rotation[j][i] * delta[j] for j in range(3)) for i in range(3))


def wheel_frame_transforms(half_wheelbase, half_track, radius):
    """Robot-base from wheel frames: aligned axes at wheel centers, metres."""
    if min(half_wheelbase, half_track, radius) <= 0:
        raise ValueError("wheel geometry must be positive")
    identity = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))
    return {name: (identity, (x, y, radius)) for name, x, y in (
        ('front_left', half_wheelbase, half_track),
        ('rear_left', -half_wheelbase, half_track),
        ('front_right', half_wheelbase, -half_track),
        ('rear_right', -half_wheelbase, -half_track))}

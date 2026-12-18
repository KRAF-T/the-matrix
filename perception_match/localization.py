"""Incremental mecanum odometry and conservative wheel/gyro heading fusion."""
from dataclasses import dataclass
from math import cos, sin, pi, hypot, isfinite

WHEELS = ('front_left', 'rear_left', 'front_right', 'rear_right')


def wrap(angle):
    return (angle + pi) % (2 * pi) - pi


@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    uncertainty_m: float = 0.0
    uncertainty_rad: float = 0.0
    inconsistent: bool = False


class Localizer:
    """Robot +X forward, +Y left; world axes as in sensor contracts.

    Encoder ticks are cumulative and keyed by wheel identifier. Gyro mounting
    is an explicit 3x3 IMU-to-base rotation. Uncertainty is a heuristic bound,
    not a calibrated probability or a guarantee of detecting translational slip.
    """
    def __init__(self, initial_pose=(0., 0., 0.), radius=.042, half_wheelbase=.092,
                 half_track=.1215, imu_to_base=((1., 0., 0.), (0., 1., 0.), (0., 0., 1.)),
                 gyro_weight=.8, disagreement_rad=.08):
        if min(radius, half_wheelbase, half_track) <= 0 or not 0 <= gyro_weight <= 1:
            raise ValueError('invalid geometry or gyro weight')
        self.pose = Pose(*initial_pose)
        self.radius, self.lever = radius, half_wheelbase + half_track
        self.rotation, self.weight, self.threshold = imu_to_base, gyro_weight, disagreement_rad
        self.encoder = self.imu_time = None
        self.gyro_since_encoder = 0.0
        self.have_gyro = False

    def update_imu(self, sample):
        t = sample.metadata.acquisition_time_s
        if not sample.metadata.valid:
            return
        if self.imu_time is not None:
            dt = t - self.imu_time
            if dt <= 0:
                raise ValueError('IMU timestamps must increase')
            if dt > .25:
                self.pose.uncertainty_rad += dt * .2
            else:
                yaw_rate = sum(self.rotation[2][i] * sample.angular_velocity_rad_s[i] for i in range(3))
                self.gyro_since_encoder += yaw_rate * dt
                self.have_gyro = True
        self.imu_time = t

    def update_encoder(self, sample):
        if not sample.metadata.valid:
            return self.pose
        ticks = dict(zip(sample.wheel_ids, sample.cumulative_ticks))
        if len(sample.wheel_ids) != 4 or set(ticks) != set(WHEELS):
            raise ValueError('expected four uniquely identified wheels')
        t = sample.metadata.acquisition_time_s
        if self.encoder is None:
            self.encoder = (t, ticks, sample.ticks_per_revolution)
            self.gyro_since_encoder = 0.0
            self.have_gyro = False
            return self.pose
        old_t, old, resolution = self.encoder
        if t <= old_t or resolution != sample.ticks_per_revolution:
            raise ValueError('encoder timestamp or resolution changed')
        d = [(ticks[w] - old[w]) * 2 * pi * self.radius / resolution for w in WHEELS]
        if not all(isfinite(v) for v in d):
            raise ValueError('invalid wheel displacement')
        fl, rl, fr, rr = d
        forward = (fl + rl + fr + rr) / 4
        left = -(fl - rl - fr + rr) / 4
        wheel_yaw = (-fl - rl + fr + rr) / (4 * self.lever)
        disagreement = abs(wrap(wheel_yaw - self.gyro_since_encoder)) if self.have_gyro else 0.
        self.pose.inconsistent = self.have_gyro and disagreement > self.threshold
        yaw = ((1 - self.weight) * wheel_yaw + self.weight * self.gyro_since_encoder
               if self.have_gyro else wheel_yaw)
        mid = self.pose.yaw + yaw / 2
        self.pose.x += cos(mid) * forward - sin(mid) * left
        self.pose.y += sin(mid) * forward + cos(mid) * left
        self.pose.yaw = wrap(self.pose.yaw + yaw)
        self.pose.uncertainty_m += .002 * hypot(forward, left) + .0001 * (t - old_t) + (.01 if self.pose.inconsistent else 0)
        self.pose.uncertainty_rad += .002 * abs(yaw) + .0001 * (t - old_t) + disagreement * .1
        self.encoder = (t, ticks, resolution)
        self.gyro_since_encoder = 0.0
        self.have_gyro = False
        return self.pose

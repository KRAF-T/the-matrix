"""IMU and encoders: drive out of the start corner, rotate in place and integrate both sensors.

Run: python3 -m examples.sdk_snippets.imu_encoders
Encoders: ``cumulative_ticks`` per wheel in ``wheel_ids`` order, ``ticks_per_revolution`` per turn.
IMU: ``angular_velocity_rad_s`` and ``specific_force_m_s2`` in the imu frame (x forward, y left, z up).
"""
import math
import time

from sensor_foundations.contracts import ImuSample, WheelEncoderSample

from ._common import connect

WHEEL_RADIUS_M = 0.042        # nominal values from sensor_config.json (robot.configuration)
HALF_TRACK_M, HALF_BASE_M = 0.1215, 0.092


def main():
    robot = connect(__doc__)
    with robot:
        sensors = robot.start_sensors()
        while sensors.latest('wheel_encoders') is None or sensors.latest('imu') is None:
            time.sleep(0.05)
        end = robot.status().time_s + 1.5
        while robot.status().time_s < end:     # back away from the table edge the robot faces: a blocked robot cannot rotate,
            robot.drive(forward=-0.5)            # while encoders still count the commanded wheel rotation
            time.sleep(0.05)
        robot.stop()
        time.sleep(0.3)
        start = sensors.latest('wheel_encoders')
        yaw, last_t = 0.0, sensors.latest('imu').metadata.acquisition_time_s
        end = robot.status().time_s + 2.0
        while robot.status().time_s < end:
            robot.drive(turn=0.5)
            imu = sensors.latest('imu')
            t = imu.metadata.acquisition_time_s
            if t > last_t:
                yaw += imu.angular_velocity_rad_s[2] * (t - last_t)      # gyro integration (drifts in reality)
                last_t = t
            time.sleep(0.02)
        robot.stop()
        time.sleep(0.2)
        stop = sensors.latest('wheel_encoders')
        turns = {w: (b - a) / stop.ticks_per_revolution for w, a, b in zip(stop.wheel_ids, start.cumulative_ticks, stop.cumulative_ticks)}
        fl, rl, fr, rr = (turns[w] * 2 * math.pi * WHEEL_RADIUS_M for w in ('front_left', 'rear_left', 'front_right', 'rear_right'))
        forward = (fl + rl + fr + rr) / 4
        encoder_yaw = (-fl - rl + fr + rr) / (4 * (HALF_TRACK_M + HALF_BASE_M))
        print('wheel turns:', {k: round(v, 2) for k, v in turns.items()})
        print(f'encoders: travelled {forward:.3f} m, heading change {math.degrees(encoder_yaw):.1f} deg')
        print(f'gyro:     heading change {math.degrees(yaw):.1f} deg   '
              f'specific force z {sensors.latest("imu").specific_force_m_s2[2]:+.2f} m/s^2 (gravity when level)')


if __name__ == '__main__':
    main()

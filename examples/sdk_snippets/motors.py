"""Mecanum control: chassis commands (drive) and independent motors (set_wheels).

Run: python3 -m examples.sdk_snippets.motors
drive(forward, right, turn): normalized -1..1 chassis request (turn > 0 = counter-clockwise).
set_wheels(front_left, rear_left, front_right, rear_right): normalized -1..1 of the maximum wheel speed.
Commands expire after 0.5 simulated seconds: renew them in a loop, never send once.
"""
import time

from ._common import connect


def hold(robot, seconds, send):
    end = robot.status().time_s + seconds
    while robot.status().time_s < end:
        send()
        time.sleep(0.05)


def main():
    robot = connect(__doc__)
    with robot:
        for name, send in [('forward', lambda: robot.drive(forward=0.4)), ('backward', lambda: robot.drive(forward=-0.4)),
                           ('strafe right', lambda: robot.drive(right=0.4)), ('strafe left', lambda: robot.drive(right=-0.4)),
                           ('rotate left', lambda: robot.drive(turn=0.5)), ('rotate right', lambda: robot.drive(turn=-0.5)),
                           ('diagonal', lambda: robot.drive(forward=0.3, right=0.3)),
                           ('front-left wheel only', lambda: robot.set_wheels(front_left=0.5)),
                           ('left side forward, right side backward', lambda: robot.set_wheels(0.4, 0.4, -0.4, -0.4))]:
            hold(robot, 1.0, send)
            status = robot.stop()
            print(f'{name:40s} done at t={status.time_s:.1f} s')
            hold(robot, 0.3, robot.stop)


if __name__ == '__main__':
    main()

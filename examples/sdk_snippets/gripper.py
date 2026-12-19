"""Gripper: command each position and read the actuator feedback from status().

Run: python3 -m examples.sdk_snippets.gripper
Commands: open, close, lift, level1, level2, level3. Feedback: height_m, target_height_m, status, holding.
``holding`` is a simulator abstraction (no sensor equivalent on the real robot).
"""
import time

from ._common import connect


def main():
    robot = connect(__doc__)
    with robot:
        for command in ('level2', 'lift', 'close', 'level3', 'level1', 'open'):
            robot.gripper(command)
            for _ in range(60):                      # settle: ~3 s
                time.sleep(0.05)
                status = robot.status()
            g = status.gripper
            print(f'{command:7s} -> height {g.height_m:.3f} m (target {g.target_height_m:.3f}) state {g.status!r} holding {g.holding}')


if __name__ == '__main__':
    main()

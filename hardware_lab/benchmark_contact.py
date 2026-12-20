#!/usr/bin/env python3
"""Exercise the laboratory's binary contact via SDK; server must be running."""
import pathlib
import sys
import time
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from match_sdk import LabRobot


def latest(robot):
    robot.contact_samples()
    time.sleep(0.25)
    samples = robot.contact_samples()
    if not samples:
        raise RuntimeError('no contact sample')
    return samples[-1]


def main():
    with LabRobot() as robot:
        robot.reset()
        before = latest(robot)
        for _ in range(7):
            robot.advance(0.1)
        after = latest(robot)
        assert not before.active and after.active, (before, after)
        print('PASS contact SDK: inactive at rest, active after 0.7 m advance')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Check the depth map at two reproducible distances, with the laboratory running."""
import json
import pathlib
import sys
import time
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from match_sdk import LabRobot


def frame(robot):
    robot.depth_frames()
    time.sleep(0.3)
    frames = robot.depth_frames()
    if not frames:
        raise RuntimeError('no depth frames')
    return frames[-1]


def main():
    with LabRobot() as robot:
        robot.reset()
        far = frame(robot)
        for _ in range(6):
            robot.advance(0.1)
        near = frame(robot)
        assert (far.rows, far.columns) == (4, 4)
        assert all(d is None or d > 1.8 for d in far.distances_m)
        stone_hits = [d for d in near.distances_m if d is not None and d < 0.5]
        assert len(stone_hits) >= 1, near
        print(json.dumps({'configuration': robot.configuration, 'initial_distances_m': far.distances_m,
                          'after_0_6m_distances_m': near.distances_m,
                          'stone_zone_hits': len(stone_hits)}, indent=2))


if __name__ == '__main__':
    main()

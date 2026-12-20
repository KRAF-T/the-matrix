#!/usr/bin/env python3
"""Run while lab_server.gd is running. Reports physical ray distances, not grasp success."""
import json
import pathlib
import subprocess
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from match_sdk.lab import LabRobot


def fresh(robot):
    robot.range_samples()  # discard readings acquired before the command
    time.sleep(0.3)  # includes the configured sensor period and latency
    samples = robot.range_samples()
    if not samples:
        raise RuntimeError('no range sample received')
    return samples[-1]


def main():
    root = pathlib.Path(__file__).resolve().parents[1]
    revision = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=root, text=True).strip()
    with LabRobot() as robot:
        robot.reset()
        config = robot.configuration
        results = []
        for step in range(7):
            if step:
                robot.advance(0.1)
            sample = fresh(robot)
            expected = 0.945 - step * 0.1
            if sample.status != 'valid' or abs(sample.distance_m - expected) > 0.002:
                raise AssertionError((step, sample, expected))
            results.append({'advance_m': round(step * 0.1, 3), 'distance_m': sample.distance_m,
                            'expected_m': expected, 'acquisition_s': sample.timestamp_s,
                            'sequence': sample.sequence})
        print(json.dumps({'revision': revision, 'working_tree_may_be_modified': True,
                          'configuration': config, 'results': results}, indent=2))


if __name__ == '__main__':
    main()

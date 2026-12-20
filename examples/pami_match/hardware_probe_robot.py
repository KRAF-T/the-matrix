"""Idle main robot that polls the hardware-lab sensors during a PAMI match (compatibility check).

Prints one JSON line at the end: samples received per sensor id and the closest valid range seen.
"""
import json
import time

from match_sdk import MatchRobot


def main():
    counts, closest = {}, None
    with MatchRobot('yellow') as robot:
        sensors = [s['id'] for s in robot.configuration.get('experimental_hardware_sensors', [])]
        robot.ready()
        robot.wait_started(timeout=120)
        while not robot.status().ended:
            try:
                for sample in robot.experimental_hardware_samples():
                    counts[sample['id']] = counts.get(sample['id'], 0) + 1
                    distance = sample.get('distance_m')
                    if isinstance(distance, (int, float)) and (closest is None or distance < closest):
                        closest = distance
            except (RuntimeError, ValueError, KeyError) as exc:
                counts['error'] = str(exc)
            time.sleep(0.1)
    print(json.dumps({'event': 'hardware_probe', 'configured': sensors, 'samples': counts, 'closest_range_m': closest}),
          flush=True)


if __name__ == '__main__':
    main()

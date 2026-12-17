"""Experimental sensor-only match client; launch Godot with --sensor-foundations."""
import argparse
import collections
import time
from sensor_foundations.contracts import RobotCommand
from sensor_foundations.simulation import SimulationConnection, SimulationSensorSource


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=5.0)
    args = parser.parse_args()
    records = collections.defaultdict(list)
    gaps = collections.Counter()
    repeats = collections.Counter()
    start = time.monotonic()
    with SimulationConnection() as robot:
        robot.start()
        sensors = SimulationSensorSource(robot)
        try:
            print('Calibration IDs:', {key: value.calibration_id for key, value in sensors.calibrations.items()})
            last_command = 0.0
            for measurement in sensors.measurements():
                now = time.monotonic()
                if now - last_command >= .2:
                    robot.send(RobotCommand(forward=.2))
                    last_command = now
                meta = measurement.metadata
                history = records[meta.sensor_id]
                if history:
                    step = meta.sequence - history[-1][0]
                    if step == 0:
                        repeats[meta.sensor_id] += 1
                    elif step > 1:
                        gaps[meta.sensor_id] += step - 1
                history.append((meta.sequence, meta.acquisition_time_s, now))
                if now - start >= args.seconds:
                    break
        finally:
            sensors.close()
    for sensor, samples in sorted(records.items()):
        sim_duration = samples[-1][1] - samples[0][1]
        wall_duration = samples[-1][2] - samples[0][2]
        print(f'{sensor}: {len(samples)} samples, simulation {(len(samples)-1)/sim_duration if sim_duration else 0:.2f} Hz, '
              f'delivery {(len(samples)-1)/wall_duration if wall_duration else 0:.2f} Hz, '
              f'missing {gaps[sensor]}, repeats {repeats[sensor]}')
    print('Absolute delivery latency unavailable: simulation and monotonic wall clocks have different epochs.')


if __name__ == '__main__':
    main()

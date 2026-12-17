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
        offset, uncertainty = robot.clock_offset()
        robot.start()
        sensors = SimulationSensorSource(robot)
        try:
            print('Calibration IDs:', {key: value.calibration_id for key, value in sensors.calibrations.items()})
            print('IMU mounting:', robot.imu_mount, 'gravity:', robot.gravity_m_s2, 'm/s²')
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
                latency = None if meta.acquisition_monotonic_us is None else now - (offset + meta.acquisition_monotonic_us / 1e6)
                history.append((meta.sequence, meta.acquisition_time_s, now, latency))
                if now - start >= args.seconds:
                    break
        finally:
            sensors.close()
    print(f'Camera packet queue drops: {sensors.dropped_packets}')
    for sensor, samples in sorted(records.items()):
        sim_duration = samples[-1][1] - samples[0][1]
        wall_duration = samples[-1][2] - samples[0][2]
        print(f'{sensor}: {len(samples)} samples, simulation {(len(samples)-1)/sim_duration if sim_duration else 0:.2f} Hz, '
              f'delivery {(len(samples)-1)/wall_duration if wall_duration else 0:.2f} Hz, '
              f'missing {gaps[sensor]}, repeats {repeats[sensor]}')
        latencies = [sample[3] * 1000 for sample in samples if sample[3] is not None]
        if latencies:
            print(f'  latency mean {sum(latencies)/len(latencies):.1f} ms, max {max(latencies):.1f} ms')
    print(f'Clock offset uncertainty at synchronization: at most approximately {uncertainty*1000:.1f} ms (assuming stable clocks).')


if __name__ == '__main__':
    main()

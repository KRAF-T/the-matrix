"""Measure sensor delivery during a match; run against an already-started Godot server."""
import argparse
import collections
import json
import time
import threading
from sensor_foundations.contracts import RobotCommand
from sensor_foundations.simulation import SimulationConnection, SimulationSensorSource


def percentile(values, p):
    ordered = sorted(values)
    if not ordered:
        return None
    return ordered[round((len(ordered) - 1) * p)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--wall-seconds', type=float, default=0)
    parser.add_argument('--slow', type=float, default=0)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    records = collections.defaultdict(list)
    ended = False
    with SimulationConnection(timeout=20) as robot:
        offset, uncertainty = robot.clock_offset()
        sensors = SimulationSensorSource(robot)
        robot.start()
        start_wall = time.monotonic()
        status = {}
        errors = []
        def monitor():
            nonlocal status, ended
            while not sensors._stop.wait(.5):
                try:
                    status = robot.request('status')
                    if status['ended'] or (args.wall_seconds and time.monotonic() - start_wall >= args.wall_seconds):
                        ended = status['ended']
                        sensors._stop.set()
                        return
                    robot.send(RobotCommand(forward=.15))
                except Exception as error:
                    errors.append(str(error))
                    sensors._stop.set()
                    return
        monitor_thread = threading.Thread(target=monitor, daemon=True)
        monitor_thread.start()
        try:
            for measurement in sensors.measurements():
                now = time.monotonic()
                meta = measurement.metadata
                latency = (now - (offset + meta.acquisition_monotonic_us / 1e6)) * 1000 if meta.acquisition_monotonic_us is not None else None
                records[meta.sensor_id].append((meta.sequence, meta.acquisition_time_s, now, latency))
                if args.slow:
                    time.sleep(args.slow)
        finally:
            sensors.close()
            monitor_thread.join(timeout=3)
        if errors:
            raise RuntimeError(errors[0])
        end_wall = time.monotonic()
    result = {'match_ended': ended, 'last_status': status, 'wall_s': end_wall - start_wall,
              'simulation_speed': status.get('time', 0) / (end_wall - start_wall),
              'clock_uncertainty_ms': uncertainty * 1000, 'receiver_dropped_packets': sensors.dropped_packets,
              'sensors': {}}
    for name, rows in sorted(records.items()):
        gaps = sum(max(0, b[0] - a[0] - 1) for a, b in zip(rows, rows[1:]))
        repeats = sum(b[0] <= a[0] for a, b in zip(rows, rows[1:]))
        sim_duration = rows[-1][1] - rows[0][1]
        wall_duration = rows[-1][2] - rows[0][2]
        latencies = [r[3] for r in rows if r[3] is not None]
        result['sensors'][name] = {'count': len(rows), 'first_sequence': rows[0][0], 'last_sequence': rows[-1][0],
            'missing_between_received': gaps, 'non_increasing': repeats,
            'acquisition_hz_received': (len(rows)-1)/sim_duration if sim_duration else None,
            'delivery_hz': (len(rows)-1)/wall_duration if wall_duration else None,
            'latency_ms_p50': percentile(latencies, .50), 'latency_ms_p95': percentile(latencies, .95),
            'latency_ms_p99': percentile(latencies, .99), 'latency_ms_max': max(latencies, default=None)}
    with open(args.output, 'w') as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result, indent=2), flush=True)


if __name__ == '__main__':
    main()

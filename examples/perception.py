"""Deterministic sensor-only example, usable with any SensorSource."""
import argparse
import hashlib
from sensor_foundations.contracts import to_json
from sensor_foundations.recording import ReplaySensorSource


def process(source, limit=None):
    digest = hashlib.sha256()
    count = 0
    for sample in source.measurements():
        digest.update(to_json(sample).encode('utf-8'))
        digest.update(b'\n')
        count += 1
        if limit is not None and count >= limit:
            break
    return {'count': count, 'sha256': digest.hexdigest()}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--session')
    parser.add_argument('--limit', type=int, default=100)
    args = parser.parse_args()
    if args.session:
        source = ReplaySensorSource(args.session)
        try:
            print(process(source, args.limit))
        finally:
            source.close()
    else:
        from sensor_foundations.simulation import SimulationConnection, SimulationSensorSource
        with SimulationConnection() as robot:
            source = SimulationSensorSource(robot)
            try:
                robot.start()
                print(process(source, args.limit))
            finally:
                source.close()


if __name__ == '__main__':
    main()

"""Create a tiny, synthetic portable session for testing (no simulator needed)."""
import argparse
from sensor_foundations.contracts import ImuSample, Metadata
from sensor_foundations.recording import SessionRecorder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination')
    args = parser.parse_args()
    writer = SessionRecorder(args.destination, configuration={'imu_enabled': True}, calibrations={},
                             metadata={'software_version': 'example-v1', 'random_seed': 0})
    for i in range(10):
        writer.write(ImuSample(Metadata('imu', i, i / 10, 'imu', session_id='example'),
                               (0., 0., 0.), (0., 0., 9.8)))
    writer.close(complete=True)


if __name__ == '__main__':
    main()

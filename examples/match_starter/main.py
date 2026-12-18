"""Minimal finite-state strategy; run one instance per team from the repo root."""
import argparse
import logging
import os

from match_sdk import MatchRobot
from sensor_foundations.contracts import WheelEncoderSample


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--team', choices=('yellow', 'blue'), default=os.environ.get('MATRIX_TEAM'), required='MATRIX_TEAM' not in os.environ)
    parser.add_argument('--command-port', type=int, default=os.environ.get('MATRIX_COMMAND_PORT'))
    parser.add_argument('--camera-port', type=int, default=os.environ.get('MATRIX_CAMERA_PORT'))
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    with MatchRobot(args.team, command_port=args.command_port, camera_port=args.camera_port) as robot:
        logging.info('sensors: %s', robot.inventory())
        robot.ready()
        robot.wait_started()
        state = 'DRIVE'
        last_command = -1.0
        for measurement in robot.measurements():
            if not isinstance(measurement, WheelEncoderSample):
                continue
            now = measurement.metadata.acquisition_time_s
            if state == 'DRIVE' and now >= 2.0:
                state = 'STOP'
                robot.stop()
                logging.info('state=%s time=%.3f encoder_ticks=%s', state, now, measurement.cumulative_ticks)
                break
            if now - last_command >= .1:
                robot.drive(forward=.2)
                last_command = now
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

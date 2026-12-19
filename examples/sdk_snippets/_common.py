"""Shared start-up for the snippets: connect, signal ready, wait for the clock to start."""
import argparse
import os

from match_sdk import MatchRobot


def connect(description, add_arguments=None):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('--team', choices=('yellow', 'blue'), default=os.environ.get('MATRIX_TEAM', 'yellow'))
    parser.add_argument('--command-port', type=int, default=os.environ.get('MATRIX_COMMAND_PORT'))
    parser.add_argument('--camera-port', type=int, default=os.environ.get('MATRIX_CAMERA_PORT'))
    if add_arguments:
        add_arguments(parser)
    args = parser.parse_args()
    robot = MatchRobot(args.team, command_port=args.command_port, camera_port=args.camera_port)
    robot.cli_args = args
    robot.ready()
    robot.wait_started(timeout=60)
    return robot

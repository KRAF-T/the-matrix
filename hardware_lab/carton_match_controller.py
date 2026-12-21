#!/usr/bin/env python3
"""Open-loop, robot-scoped SDK controller for a staged two-robot carton match."""
import argparse
import json
import os
from pathlib import Path
import sys
import time
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from match_sdk import MatchRobot


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--log', required=True)
    a = p.parse_args()
    team = os.environ['MATRIX_TEAM']
    with open(a.log, 'w') as log, MatchRobot(team, command_port=int(os.environ['MATRIX_COMMAND_PORT']),
                                             camera_port=int(os.environ['MATRIX_CAMERA_PORT']), timeout=10) as robot:
        robot.ready()
        status = robot.wait_started(timeout=60, poll_interval=.01)
        closed = lifted = False
        last_log = -1.
        while not status.ended:
            t = status.time_s
            if team == 'yellow' and t >= 1 and not closed:
                status = robot.gripper('close'); closed = True
            if team == 'yellow' and t >= 1.6 and not lifted:
                status = robot.gripper('lift'); lifted = True
            phase = (max(0., t - 2.5)) % 16
            f = turn = 0.
            if t >= 2.5:
                if phase < 2.5: f = -.45
                elif phase < 4: turn = .25
                elif phase < 6.5: f = .45
                elif phase < 8: turn = -.25
            if team == 'blue':
                f = .25 if 2 < (t % 12) < 5 else (-.25 if 7 < (t % 12) < 10 else 0.)
                turn = .15 if 5 <= (t % 12) < 6 else 0.
            try:
                status = robot.drive(forward=f, turn=turn)
            except RuntimeError as exc:
                # The match may end between the last reply and this command.
                if str(exc) != 'match inactif':
                    raise
                status = robot.status()
                if not status.ended:
                    raise
            if t >= last_log + .2 or status.ended:
                log.write(json.dumps({'t': status.time_s, 'team':team,'holding': status.gripper.holding,
                                      'height_m':status.gripper.height_m,'status':status.gripper.status,
                                      'command_forward':f,'command_turn':turn, 'ended':status.ended})+'\n')
                log.flush(); last_log = t
            time.sleep(.005)
    return 0

if __name__ == '__main__':
    sys.exit(main())

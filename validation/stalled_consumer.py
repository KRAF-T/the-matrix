"""Program that hangs for a while (to check captured-versus-delivered reporting).

    python3 -m validation.stalled_consumer --read-s 10 --stall-s 25 --out DIR
Reads the sensor stream, then freezes the whole process (SIGSTOP, as a hung program would; a helper shell
process sends SIGCONT after --stall-s seconds). The simulator keeps capturing, its camera socket backs up and
frames are not delivered; after the resume the program reads again.
"""
import argparse
import os
import signal
import subprocess
import time

from match_sdk import MatchRobot


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--team', default=os.environ.get('MATRIX_TEAM'))
    ap.add_argument('--read-s', type=float, default=10)
    ap.add_argument('--stall-s', type=float, default=25)
    ap.add_argument('--out')
    args = ap.parse_args()
    robot = MatchRobot(args.team)
    robot.ready()
    robot.wait_started(timeout=120)
    stream = robot.sensor_stream()
    samples = stream.measurements()
    counts = {'before': 0, 'after': 0}
    start = time.monotonic()
    while time.monotonic() - start < args.read_s:
        next(samples)
        counts['before'] += 1
    subprocess.Popen(['sh', '-c', f'sleep {args.stall_s}; kill -CONT {os.getpid()}'], start_new_session=True)
    os.kill(os.getpid(), signal.SIGSTOP)         # hung: nothing is read or sent until SIGCONT
    try:
        while not robot.status().ended:
            next(samples)
            counts['after'] += 1
    except (StopIteration, OSError, ConnectionError):
        pass
    finally:
        robot.close()
    if args.out:
        import json
        open(args.out, 'w').write(json.dumps(counts))


if __name__ == '__main__':
    main()

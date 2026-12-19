"""Match lifecycle: ready, start, clock, remaining time, safe stop and error handling.

Run: python3 -m examples.sdk_snippets.lifecycle
"""
import time

from match_sdk import MatchRobot
from ._common import connect


def main():
    robot = connect(__doc__)                   # ready() + wait_started(): the clock only runs when both programs are ready
    try:
        for _ in range(48):
            status = robot.status()
            if _ % 8 == 0:
                print(f't={status.time_s:6.2f} s remaining={status.remaining_s:6.2f} s lifecycle={status.lifecycle}')
            if status.ended or status.remaining_s < 1.0:
                break                            # stop moving shortly before the end
            robot.drive(forward=0.2)
            time.sleep(0.05)
    except (OSError, ConnectionError) as exc:  # simulator closed the connection: nothing more can be sent
        print('connection lost:', exc)
    except RuntimeError as exc:                # the simulator refused a command (e.g. match not active)
        print('command refused:', exc)
    finally:
        try:
            robot.stop()
        finally:
            robot.close()


if __name__ == '__main__':
    main()

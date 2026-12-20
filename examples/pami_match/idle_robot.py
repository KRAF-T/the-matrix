"""Main robot that only starts the match and stays in its throne room (PAMI development)."""
import time

from match_sdk import MatchRobot


def main():
    with MatchRobot('yellow') as robot:
        robot.ready()
        robot.wait_started(timeout=120)
        while not robot.status().ended:
            time.sleep(0.2)


if __name__ == '__main__':
    main()

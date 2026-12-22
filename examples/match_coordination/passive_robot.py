"""Main robot that only starts the match and stays in its throne room: the *inactive opponent* scenario.

The team comes from MATRIX_TEAM (set by the supervisor), so the same program serves both colours.
"""
import os
import time

from match_sdk import MatchRobot


def main():
    team = os.environ.get("MATRIX_TEAM", "blue")
    with MatchRobot(team) as robot:
        robot.ready()
        robot.wait_started(timeout=120)
        while not robot.status().ended:
            time.sleep(0.2)


if __name__ == "__main__":
    main()

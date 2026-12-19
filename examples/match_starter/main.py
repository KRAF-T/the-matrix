"""Starter match program: exercises and checks every public SDK interface.

Run one instance per team (see docs/MATCH-DEVELOPER-GUIDE.md). Phases, in simulated seconds:

    READ     read every sensor for 1 s
    GRIPPER  open / level1 / close / lift / open, watching the feedback (done while stationary)
    BACKWARD chassis backward (the start pose faces the table edge: back away first)
    FORWARD  chassis forward           -> all four wheels turn forward
    LATERAL  chassis to the right      -> mecanum diagonal pattern (FL+, RL-, FR-, RR+)
    ROTATE   rotate counter-clockwise  -> positive yaw rate on the gyroscope
    WHEELS   each motor alone for 0.4 s with set_wheels()
    STOP     stop and report; the program also stops if the match ends or time runs low

The program only uses the public ``match_sdk`` package. It exits with status 1 if a check fails.
"""
import argparse
import logging
import math
import os
import sys
import time

from match_sdk import MatchRobot

LOG = logging.getLogger('starter')
LOOP_S = 0.05                 # wall-clock pause between control iterations (commands expire after 0.5 sim s)
SAFETY_MARGIN_S = 1.0         # stop moving this long before the end of the match
WHEELS = ('front_left', 'rear_left', 'front_right', 'rear_right')


class MatchOver(Exception):
    """Raised when the match has ended or the remaining time is too short to continue."""


class Starter:
    def __init__(self, robot):
        self.robot = robot
        self.sensors = robot.start_sensors()
        self.results = {}
        self.status = robot.status()

    # -- time ---------------------------------------------------------------------------------
    def tick(self):
        """Refresh the match clock (the status also keeps the 0.5 s command watchdog informed)."""
        time.sleep(LOOP_S)
        self.sensors.check()                       # raises if the sensor feed died (disconnection)
        self.status = self.robot.status()
        if self.status.ended or self.status.remaining_s < SAFETY_MARGIN_S:
            raise MatchOver(f'match over: ended={self.status.ended} remaining={self.status.remaining_s:.1f}s')
        return self.status.time_s

    def run_for(self, duration_s, command):
        """Call ``command()`` every iteration for ``duration_s`` simulated seconds."""
        end = self.status.time_s + duration_s
        while self.tick() < end:
            command()

    # -- sensor helpers -------------------------------------------------------------------------
    def ticks(self):
        sample = self.sensors.latest('wheel_encoders')
        return None if sample is None else dict(zip(sample.wheel_ids, sample.cumulative_ticks))

    def yaw_rate(self):
        sample = self.sensors.latest('imu')
        return None if sample is None else sample.angular_velocity_rad_s[2]

    def check(self, name, ok, detail=''):
        self.results[name] = bool(ok)
        LOG.info('%-28s %s %s', name, 'PASS' if ok else 'FAIL', detail)

    # -- phases ---------------------------------------------------------------------------------
    def read_sensors(self):
        self.run_for(1.0, lambda: None)
        # 'central' is present only when the configuration gives each team its own mast camera (central_camera_owner).
        cameras = tuple(self.robot.inventory()['cameras'])
        for sensor_id in ('lidar', 'imu', 'wheel_encoders', 'robot', 'lateral') + (('central',) if 'central' in cameras else ()):
            sample = self.sensors.latest(sensor_id)
            if sample is None:
                self.check('sensor ' + sensor_id, False, 'no sample received')
                continue
            detail = f'{self.sensors.rate_hz(sensor_id):.1f} Hz, age {self.sensors.age_s(sensor_id):.2f} s'
            if sensor_id == 'lidar':
                valid = [d for d, ok in zip(sample.distances_m, sample.valid_points) if ok]
                detail += f', {len(valid)}/{len(sample.distances_m)} valid points'
            elif sensor_id in ('robot', 'lateral', 'central'):
                detail += f', {sample.width}x{sample.height} {sample.encoding}, {len(sample.image)} bytes'
            self.check('sensor ' + sensor_id, True, detail)

    def move(self, name, command, expect):
        before = self.ticks()
        yaw_before = 0.0
        yaw_sum = [0.0, 0]

        def step():
            command()
            rate = self.yaw_rate()
            if rate is not None:
                yaw_sum[0] += rate
                yaw_sum[1] += 1
        self.run_for(1.5, step)
        self.robot.stop()
        after = self.ticks()
        if before is None or after is None:
            self.check(name, False, 'no encoder data')
            return
        delta = {wheel: after[wheel] - before[wheel] for wheel in WHEELS}
        mean_yaw = yaw_sum[0] / max(1, yaw_sum[1])
        self.check(name, expect(delta, mean_yaw), f'ticks {delta} mean gyro z {mean_yaw:+.3f} rad/s ({yaw_sum[1]} samples)')
        self.run_for(0.3, self.robot.stop)

    def single_wheels(self):
        seen = {}
        for index, wheel in enumerate(WHEELS):
            values = [0.0] * 4
            values[index] = 0.4
            before = self.ticks()
            self.run_for(0.4, lambda: self.robot.set_wheels(*values))
            after = self.ticks()
            self.robot.stop()
            seen[wheel] = (after[wheel] - before[wheel]) if before and after else 0
            self.run_for(0.2, self.robot.stop)
        self.check('motors (set_wheels)', all(v > 0 for v in seen.values()), f'ticks {seen}')

    def gripper(self):
        feedback = []
        for command in ('open', 'level1', 'close', 'lift', 'open'):
            self.robot.gripper(command)
            self.run_for(1.2, self.robot.stop)
            g = self.status.gripper
            feedback.append((command, round(g.height_m, 3), g.status, g.holding))
            LOG.info('gripper %-7s height %.3f m target %.3f m status %r holding %s',
                     command, g.height_m, g.target_height_m, g.status, g.holding)
        heights = {row[1] for row in feedback}
        self.check('gripper feedback', len(heights) > 1, f'{len(heights)} distinct heights')

    def run(self):
        phases = [
            ('read sensors', self.read_sensors),
            ('gripper', self.gripper),
            ('backward', lambda: self.move('drive backward', lambda: self.robot.drive(forward=-0.5),
                                           lambda d, w: all(d[k] < 0 for k in WHEELS))),
            ('forward', lambda: self.move('drive forward', lambda: self.robot.drive(forward=0.3),
                                          lambda d, w: all(d[k] > 0 for k in WHEELS))),
            ('lateral', lambda: self.move('drive right', lambda: self.robot.drive(right=0.3),
                                          lambda d, w: d['front_left'] > 0 and d['rear_right'] > 0 and d['rear_left'] < 0 and d['front_right'] < 0)),
            ('rotate', lambda: self.move('rotate counter-clockwise', lambda: self.robot.drive(turn=0.5),
                                         lambda d, w: w > 0.05 and d['front_right'] > 0 and d['front_left'] < 0)),
            ('wheels', self.single_wheels),
        ]
        try:
            for name, phase in phases:
                LOG.info('--- %s (t=%.1f s, %.1f s left)', name, self.status.time_s, self.status.remaining_s)
                phase()
        except MatchOver as exc:
            LOG.warning('%s', exc)
        finally:
            self.robot.stop()              # always leave the motors stopped
        failed = [name for name, ok in self.results.items() if not ok]
        LOG.info('summary: %d passed, %d failed %s', len(self.results) - len(failed), len(failed), failed)
        return 1 if failed or not self.results else 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--team', choices=('yellow', 'blue'), default=os.environ.get('MATRIX_TEAM'),
                        required='MATRIX_TEAM' not in os.environ)
    parser.add_argument('--command-port', type=int, default=os.environ.get('MATRIX_COMMAND_PORT'))
    parser.add_argument('--camera-port', type=int, default=os.environ.get('MATRIX_CAMERA_PORT'))
    parser.add_argument('--start-timeout', type=float, default=60.0, help='wall seconds to wait for the other program')
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    with MatchRobot(args.team, command_port=args.command_port, camera_port=args.camera_port) as robot:
        LOG.info('team %s, marker %s, sensors %s', args.team, robot.marker_id, robot.inventory())
        robot.ready()
        robot.wait_started(timeout=args.start_timeout)
        return Starter(robot).run()


if __name__ == '__main__':
    sys.exit(main())

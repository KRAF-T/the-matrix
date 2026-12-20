"""Maneuver bench in the Godot simulator (CONTROL-LOOP-STABILITY-001).

One robot program (run by match_supervisor.py, one per team) that drives a fixed sequence of maneuvers in its
start area with the full runtime stack (sensor pump, estimator, LiDAR landmarks, pose controller), at an imposed
loop rate, with optional command latency and period jitter injected on the program side.  The yellow program also
runs the evaluation probe (ground truth of both robots, ``--evaluation`` simulator flag) on its own thread into a
separate file: nothing from it reaches the strategy or the controller.

    # launched by validation/control_bench/godot_bench.py; standalone:
    python -m validation.control_bench.godot_maneuvers --team yellow --rate 15 --latency 0.03 --jitter 0.3 \\
        --log out/yellow.jsonl --truth out/truth.jsonl

Maneuvers are in the team frame, inside x in [-0.40, 0.40], y in [0.6, 1.3] (away from the quarries at
x = +-0.92), so both teams play the same sequence, rotated by pi, without meeting.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import signal
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from match_sdk import MatchRobot  # noqa: E402

from autonomy.config import _dataclass_from, apply_bridge_limits, load_run_config  # noqa: E402
from autonomy.control import BodyCommand, MotionLimits  # noqa: E402
from autonomy.controller import AutonomousController, ControllerConfig  # noqa: E402
from autonomy.estimator import EstimatorConfig  # noqa: E402
from autonomy.geometry import Pose2D  # noqa: E402
from autonomy.interface import RobotInterface  # noqa: E402
from autonomy.lidar import LidarConfig  # noqa: E402
from autonomy.strategy import MatchStrategy, StrategyConfig  # noqa: E402
from validation.control_bench.scenarios import CARRY, NORMAL, PRECISE, SLOW, TRAVEL  # noqa: E402

H = math.pi / 2
SEQUENCE = [
    ("short_position", Pose2D(0.00, 1.11, H), PRECISE),
    ("long_position", Pose2D(0.35, 0.65, H), TRAVEL),
    ("lateral", Pose2D(-0.35, 0.65, H), NORMAL),
    ("rotation", Pose2D(-0.35, 0.65, 0.0), TRAVEL),
    ("mecanum_combined", Pose2D(0.30, 1.00, math.pi), TRAVEL),
    ("precise_approach", Pose2D(0.12, 1.00, math.pi), SLOW),
    ("drop_pose", Pose2D(0.00, 0.85, H), PRECISE),
    ("carry_profile", Pose2D(0.00, 1.10, H), CARRY),
]
MANEUVER_TIMEOUT_S = 10.0


class ManeuverStrategy(MatchStrategy):
    """INIT (gyro bias), then the maneuver sequence in a loop until the return time."""

    def __init__(self, config, log):
        super().__init__(config, log)
        self.index = 0
        self.cycle = 0
        self.started_at = None

    def state_departure(self, ctx):
        name, goal, lim = SEQUENCE[self.index]
        if self.started_at is None:
            self.started_at = ctx.t
            self.log("maneuver_start", t=ctx.t, name=name, cycle=self.cycle, goal=goal.as_list(),
                     pos_tolerance=lim["pos_tolerance"], yaw_tolerance=lim["yaw_tolerance"])
        cmd, done = self.goto(ctx, goal, MotionLimits(**lim))
        timed_out = ctx.t - self.started_at > MANEUVER_TIMEOUT_S
        if done or timed_out:
            p = ctx.estimate.pose
            self.log("maneuver_end", t=ctx.t, name=name, cycle=self.cycle, done=done, duration=ctx.t - self.started_at,
                     estimate=[p.x, p.y, p.yaw], goal=goal.as_list(), jumps=self.ctrl.jumps)
            self.index = (self.index + 1) % len(SEQUENCE)
            if self.index == 0:
                self.cycle += 1
            self.started_at = None
            self.ctrl.goal = None
            self.state_since = ctx.t          # keep the strategy's own state timeout out of the way
            return BodyCommand() if done else cmd
        return cmd


class DelayedInterface(RobotInterface):
    """Motion commands leave ``latency +- latency_jitter`` seconds (wall) after the controller issued them."""

    def __init__(self, robot, latency, latency_jitter, rng):
        super().__init__(robot)
        self.latency, self.latency_jitter, self.rng = latency, latency_jitter, rng
        self._queue = []
        self._cv = threading.Condition()
        self._stop = False
        self._thread = threading.Thread(target=self._sender, daemon=True, name="delayed-commands")
        self._thread.start()

    def _sender(self):
        while True:
            with self._cv:
                while not self._stop and not self._queue:
                    self._cv.wait()
                if self._stop:
                    return
                due, method, args = self._queue[0]
                wait = due - time.monotonic()
                if wait > 0:
                    self._cv.wait(wait)
                    continue
                self._queue.pop(0)
            try:
                RobotInterface._call(self, method, *args)
            except RuntimeError:
                pass

    def _enqueue(self, method, *args):
        delay = max(0.0, self.latency + self.rng.uniform(-self.latency_jitter, self.latency_jitter))
        with self._cv:
            self._queue.append((time.monotonic() + delay, method, args))
            self._queue.sort(key=lambda item: item[0])
            self._cv.notify()

    def drive(self, forward, right, turn):
        self._enqueue(self._robot.drive, float(forward), float(right), float(turn))

    def stop(self):
        self._enqueue(self._robot.stop)

    def close(self):
        with self._cv:
            self._stop = True
            self._cv.notify()


class BenchController(AutonomousController):
    """Loop paced at ``1/rate`` with uniform relative jitter on each period."""

    def __init__(self, *a, rate_hz, jitter, rng, **kw):
        super().__init__(*a, **kw)
        self.rate_hz, self.jitter, self.rng = rate_hz, jitter, rng

    def _tick_sleep(self, busy_s):
        period = (1.0 / self.rate_hz) * (1.0 + self.rng.uniform(-self.jitter, self.jitter))
        time.sleep(max(0.0, period - busy_s))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--team", default=os.environ.get("MATRIX_TEAM", "yellow"))
    ap.add_argument("--config", default=str(ROOT / "autonomy" / "configs" / "stack_fast.json"))
    ap.add_argument("--rate", type=float, default=30.0)
    ap.add_argument("--jitter", type=float, default=0.0)
    ap.add_argument("--latency", type=float, default=0.0)
    ap.add_argument("--latency-jitter", type=float, default=0.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--log", required=True)
    ap.add_argument("--metrics")
    ap.add_argument("--truth", help="yellow only: ground-truth file written by the evaluation probe")
    args = ap.parse_args(argv)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(SystemExit(0)))
    run_cfg = load_run_config(args.config)
    apply_bridge_limits(run_cfg)
    from autonomy.recording import JsonlLog
    Path(args.log).parent.mkdir(parents=True, exist_ok=True)
    log = JsonlLog(Path(args.log))
    log("bench_config", t=0.0, rate=args.rate, jitter=args.jitter, latency=args.latency,
        latency_jitter=args.latency_jitter, team=args.team)
    rng = random.Random(args.seed + (0 if args.team == "yellow" else 1000))
    probe = None
    with MatchRobot(args.team, command_port=int(os.environ.get("MATRIX_COMMAND_PORT", 0)) or None,
                    camera_port=int(os.environ.get("MATRIX_CAMERA_PORT", 0)) or None, timeout=10.0) as robot:
        if args.truth and args.team == "yellow":
            from autonomy.evaluation import GroundTruthProbe   # evaluation only, separate thread and file
            probe = GroundTruthProbe(robot.connection, Path(args.truth), period_s=0.05)
        iface = (DelayedInterface(robot, args.latency, args.latency_jitter, rng)
                 if args.latency > 0 or args.latency_jitter > 0 else RobotInterface(robot))
        controller = BenchController(
            iface, robot.sensor_stream(), robot.camera_calibrations, robot.configuration, log,
            strategy_config=_dataclass_from(StrategyConfig, {**(run_cfg.get("strategy") or {}),
                                                              "return_time_s": 97.0, "final_stop_time_s": 98.0}),
            estimator_config=_dataclass_from(EstimatorConfig, run_cfg.get("estimator")),
            lidar_config=_dataclass_from(LidarConfig, run_cfg.get("lidar")),
            controller_config=_dataclass_from(ControllerConfig, {**(run_cfg.get("controller") or {}), "team": args.team,
                                                                  "robot_tag_id": robot.marker_id,
                                                                  "start_timeout_wall_s": 60.0}),
            imu_mount=robot.imu_mount, gravity=robot.gravity_m_s2 or 9.8,
            strategy_factory=lambda cfg, lg: ManeuverStrategy(cfg, lg), rate_hz=args.rate, jitter=args.jitter, rng=rng)
        try:
            if probe:
                probe.start()
            controller.run(max_wall_s=400.0)
        finally:
            if probe:
                probe.close()
            if isinstance(iface, DelayedInterface):
                iface.close()
            if args.metrics:
                Path(args.metrics).write_text(json.dumps(controller.summary(), indent=1, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())

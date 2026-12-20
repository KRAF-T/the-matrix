"""Reference match program: the autonomous strategy run as one independent robot process.

    python3 -m autonomy.program --team yellow
    python3 -m autonomy.program --team blue

It talks to the simulator exclusively through the public ``match_sdk`` and has no access to
evaluation or ground-truth channels.  When the supervisor runs the team's beacon computers it sets
MATRIX_BEACON_PORT / MATRIX_BEACON_KEY (and MATRIX_BEACON_REPORTS): the program then listens to the beacon
observations there (``beacons.receiver.ObservationReceiver``) and fuses them (section
``distributed_perception.fusion`` of the configuration). The same code plays both teams; only ``--team`` (or
``MATRIX_TEAM``) and the ports differ. See docs/MATCH-DEVELOPER-GUIDE.md.
"""
from __future__ import annotations

import argparse
import logging
import os
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from match_sdk import MatchRobot  # noqa: E402

from .config import _dataclass_from, apply_bridge_limits, load_run_config, strategy_factory_from  # noqa: E402
from .controller import AutonomousController, ControllerConfig  # noqa: E402
from .estimator import EstimatorConfig  # noqa: E402
from .interface import RobotInterface  # noqa: E402
from .lidar import LidarConfig  # noqa: E402
from .strategy import StrategyConfig  # noqa: E402

DEFAULT_CONFIG = REPO / "autonomy" / "configs" / "base.json"
LOG = logging.getLogger("reference_match")


def _no_log(_event, **_values):
    pass


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--team", choices=("yellow", "blue"), default=os.environ.get("MATRIX_TEAM"),
                    required="MATRIX_TEAM" not in os.environ)
    ap.add_argument("--command-port", type=int, default=os.environ.get("MATRIX_COMMAND_PORT"))
    ap.add_argument("--camera-port", type=int, default=os.environ.get("MATRIX_CAMERA_PORT"))
    ap.add_argument("--config", default=str(DEFAULT_CONFIG), help="strategy/estimator tuning (JSON); same file for both teams")
    ap.add_argument("--log", help="write the controller decision log (JSONL) to this file")
    ap.add_argument("--start-timeout", type=float, default=60.0)
    ap.add_argument("--metrics", help="write the controller summary (timing, loop and transport latency) to this JSON file")
    args = ap.parse_args(argv)
    # The supervisor ends the controllers with SIGTERM once the match is over: unwind normally so that the robot
    # is stopped, the sensor source closed and the metrics written.
    import signal
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(SystemExit(0)))
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    run_cfg = load_run_config(args.config)
    apply_bridge_limits(run_cfg)
    log = _no_log
    if args.log:
        from .recording import JsonlLog
        Path(args.log).parent.mkdir(parents=True, exist_ok=True)
        log = JsonlLog(Path(args.log))
    receiver = None
    if os.environ.get("MATRIX_BEACON_PORT") and os.environ.get("MATRIX_BEACON_KEY"):
        from beacons.receiver import ObservationReceiver
        reports = os.environ.get("MATRIX_BEACON_REPORTS")
        receiver = ObservationReceiver(
            args.team, bytes.fromhex(os.environ["MATRIX_BEACON_KEY"]),
            bind=("127.0.0.1", int(os.environ["MATRIX_BEACON_PORT"])),
            report_to=(reports.rsplit(":", 1)[0], int(reports.rsplit(":", 1)[1])) if reports else None).start()
        LOG.info("beacon observations on port %s", os.environ["MATRIX_BEACON_PORT"])
    dp = run_cfg.get("distributed_perception") or {}
    beacon_overrides = {"beacon_fusion": dp.get("fusion", {})} if receiver else {}
    with MatchRobot(args.team, command_port=args.command_port, camera_port=args.camera_port, timeout=10.0) as robot:
        LOG.info("team %s marker %s sensors %s", args.team, robot.marker_id, robot.inventory())
        controller = AutonomousController(
            RobotInterface(robot), robot.sensor_stream(), robot.camera_calibrations, robot.configuration, log,
            strategy_config=_dataclass_from(StrategyConfig, run_cfg.get("strategy")),
            estimator_config=_dataclass_from(EstimatorConfig, run_cfg.get("estimator")),
            lidar_config=_dataclass_from(LidarConfig, run_cfg.get("lidar")),
            controller_config=_dataclass_from(ControllerConfig, {**(run_cfg.get("controller") or {}),
                                                                  **beacon_overrides,
                                                                  "team": args.team, "robot_tag_id": robot.marker_id,
                                                                  "start_timeout_wall_s": args.start_timeout}),
            imu_mount=robot.imu_mount, gravity=robot.gravity_m_s2 or 9.8,
            strategy_factory=strategy_factory_from(run_cfg), observation_source=receiver)
        try:
            controller.run(max_wall_s=400.0)
        finally:
            summary = controller.summary()
            if receiver is not None:
                receiver.close()
                summary["beacon_receiver"] = receiver.summary()
            if args.metrics:
                import json
                Path(args.metrics).parent.mkdir(parents=True, exist_ok=True)
                Path(args.metrics).write_text(json.dumps(summary, indent=1, default=str))
        LOG.info("finished: state %s result %s", controller.strategy.state, controller.strategy.result)
    return 0


if __name__ == "__main__":
    sys.exit(main())

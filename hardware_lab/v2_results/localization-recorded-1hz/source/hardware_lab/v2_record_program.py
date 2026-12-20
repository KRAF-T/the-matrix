#!/usr/bin/env python3
"""Reference controller with optional asynchronous sensor recording for replay."""
import argparse
import json
import logging
import os
from pathlib import Path
import signal
import sys

ROOT=Path(__file__).resolve().parents[1]; sys.path.insert(0,str(ROOT))
from match_sdk import MatchRobot
from autonomy.config import _dataclass_from, apply_bridge_limits, load_run_config, strategy_factory_from
from autonomy.controller import AutonomousController, ControllerConfig
from autonomy.estimator import EstimatorConfig
from autonomy.interface import RobotInterface
from autonomy.lidar import LidarConfig
from autonomy.recording import AsyncSessionRecorder, JsonlLog
from autonomy.strategy import StrategyConfig


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--team',choices=('yellow','blue'),default=os.environ.get('MATRIX_TEAM'),required='MATRIX_TEAM' not in os.environ)
    p.add_argument('--command-port',type=int,default=os.environ.get('MATRIX_COMMAND_PORT'))
    p.add_argument('--camera-port',type=int,default=os.environ.get('MATRIX_CAMERA_PORT'))
    p.add_argument('--config',default='autonomy/configs/stack_fast.json'); p.add_argument('--log',required=True)
    p.add_argument('--metrics',required=True); p.add_argument('--record',required=True)
    args=p.parse_args(); signal.signal(signal.SIGTERM,lambda *_:(_ for _ in ()).throw(SystemExit(0)))
    cfg=load_run_config(args.config); apply_bridge_limits(cfg); log=JsonlLog(Path(args.log))
    with MatchRobot(args.team,command_port=args.command_port,camera_port=args.camera_port,timeout=10.) as robot:
        recorder=AsyncSessionRecorder(Path(args.record),robot.configuration,robot.camera_calibrations,
                                      {'session_id':robot.session_id,'team':args.team,'purpose':'v2 localization replay'},
                                      sensors=['wheel_encoders','imu','lidar','central','lateral','robot'])
        if recorder.error is not None: raise RuntimeError(f'recorder startup failed: {recorder.error}')
        controller=AutonomousController(RobotInterface(robot),robot.sensor_stream(),robot.camera_calibrations,robot.configuration,log,
            recorder=recorder,strategy_config=_dataclass_from(StrategyConfig,cfg.get('strategy')),
            estimator_config=_dataclass_from(EstimatorConfig,cfg.get('estimator')),
            lidar_config=_dataclass_from(LidarConfig,cfg.get('lidar')),
            controller_config=_dataclass_from(ControllerConfig,{**(cfg.get('controller') or {}),'team':args.team,'robot_tag_id':robot.marker_id,'start_timeout_wall_s':60}),
            imu_mount=robot.imu_mount,gravity=robot.gravity_m_s2 or 9.8,strategy_factory=strategy_factory_from(cfg))
        try: controller.run(max_wall_s=400.)
        finally:
            recorder.close(); Path(args.metrics).write_text(json.dumps({**controller.summary(),'recording':{'dropped':recorder.dropped,'written':recorder.written,'error':str(recorder.error) if recorder.error else None}},indent=2,default=str))
            log.close()
        if recorder.error or recorder.dropped: raise RuntimeError(f'recording error={recorder.error} dropped={recorder.dropped}')
    return 0

if __name__=='__main__': sys.exit(main())

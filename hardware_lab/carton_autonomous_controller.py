#!/usr/bin/env python3
"""Experimental SDK stack pickup from the nominal start using odometry and a range gate.

The nominal field map is an input. No supervisor pose or stone truth is read.
Ideal sensors and geometric grasp feedback remain simulation assumptions.
"""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from match_sdk import MatchRobot
from autonomy.control import PoseController, MotionLimits
from autonomy.geometry import Pose2D
from autonomy.odometry import MecanumOdometry, WheelGeometry, integrate


def carry_limits(profile):
    if profile=='gentle':
        return MotionLimits(max_speed=.12,accel=.25,max_turn=.35,turn_accel=.6,
                            pos_tolerance=.012,yaw_tolerance=.025,min_speed=.01,min_turn=.025,settle_s=.25)
    if profile=='fast':
        return MotionLimits(max_speed=.35,accel=1.5,max_turn=1.2,turn_accel=3.,
                            pos_tolerance=.012,yaw_tolerance=.025,min_speed=.01,min_turn=.025,settle_s=.25)
    raise ValueError('unknown profile')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--log',required=True);p.add_argument('--carry-profile',choices=['gentle','fast'],default='gentle')
    args=p.parse_args();team=os.environ['MATRIX_TEAM']
    if team!='yellow':raise ValueError('this experimental route is for yellow only')
    with open(args.log,'w') as log, MatchRobot(team,command_port=int(os.environ['MATRIX_COMMAND_PORT']),
            camera_port=int(os.environ['MATRIX_CAMERA_PORT']),timeout=10) as robot:
        cache=robot.start_sensors()
        odom=MecanumOdometry(WheelGeometry.from_configuration(robot.configuration))
        sim=robot.configuration['simulation'];max_speed=float(sim.get('robot_max_speed_m_s',.35));max_turn=float(sim.get('robot_max_turn_rad_s',1.6))
        pose=(0.,1.16,math.pi/2);pose_time=None;last_seq=None
        approach=MotionLimits(max_speed=.18,accel=.4,max_turn=.8,turn_accel=1.5,
                              pos_tolerance=.003,yaw_tolerance=.012,min_speed=.006,min_turn=.02,settle_s=.25)
        controller=PoseController(approach)
        # Back out of the starting area before swinging the extended jaws.
        state='CLEAR_START';controller.set_goal(Pose2D(0.,.90,math.pi/2),rotate_first=True)
        robot.ready();status=robot.wait_started(timeout=60,poll_interval=.01)
        range_sample=None;next_range=0.;last_log=-1.;action_t=0.;carry_started=None
        def event(kind, **values):
            log.write(json.dumps({'event':kind,'t':status.time_s,'state':state,**values})+'\n');log.flush()
        event('start',pose=list(pose),profile=args.carry_profile)
        while not status.ended:
            t=status.time_s
            cache.check()
            sample=cache.latest('wheel_encoders')
            if sample and sample.metadata.sequence!=last_seq:
                last_seq=sample.metadata.sequence
                inc=odom.update(sample)
                if inc:
                    pose=integrate(pose,inc);pose_time=inc.time_s
            if t>=next_range:
                next_range=t+.08
                for item in robot.experimental_hardware_samples():
                    if item.get('id')=='front_range': range_sample=item
            command=None
            if state in ('CLEAR_START','NAV','ALIGN','RETREAT','TURN','TRANSPORT'):
                if pose_time is None or t-pose_time>.35:
                    robot.stop()
                else:
                    command,done=controller.step(Pose2D(*pose),t,pose_time=pose_time)
                    if done:
                        if state=='CLEAR_START':
                            event('start_cleared',pose=list(pose));state='NAV'
                            controller.set_goal(Pose2D(.50,1.08,0.),rotate_first=True,limits=approach)
                        elif state=='NAV':
                            event('waypoint_reached',pose=list(pose));state='ALIGN'
                            controller.set_goal(Pose2D(.67,1.08,0.),limits=MotionLimits(max_speed=.06,accel=.18,max_turn=.35,turn_accel=.6,pos_tolerance=.0025,yaw_tolerance=.01,min_speed=.004,min_turn=.015,settle_s=.3))
                        elif state=='ALIGN':
                            fresh=range_sample and range_sample.get('status')=='valid' and t-float(range_sample['timestamp_s'])<.35
                            value=float(range_sample['distance_m']) if fresh else None
                            event('range_gate',pose=list(pose),fresh=bool(fresh),distance_m=value)
                            if fresh and .025<=value<=.075:
                                robot.stop();status=robot.gripper('close');action_t=t;state='GRASP';event('close')
                            else:
                                state='FAILED';event('failure',reason='range_gate')
                        elif state=='RETREAT':
                            event('retreat_done',pose=list(pose));state='TURN'
                            controller.set_goal(Pose2D(.33,1.08,.8),limits=carry_limits(args.carry_profile))
                        elif state=='TURN':
                            event('turn_done',pose=list(pose));state='TRANSPORT'
                            controller.set_goal(Pose2D(.10,.98,.8),limits=carry_limits(args.carry_profile))
                        else:
                            event('transport_done',pose=list(pose));state='COMPLETE'
                        command=None
            elif state=='GRASP':
                if status.gripper.holding:
                    event('grasp_confirmed',pose=list(pose));status=robot.gripper('lift');action_t=t;state='LIFT'
                elif t-action_t>2.:
                    state='FAILED';event('failure',reason='grasp_not_confirmed')
            elif state=='LIFT':
                if status.gripper.holding and status.gripper.height_m>=.064:
                    state='RETREAT';carry_started=t;event('lift_confirmed',pose=list(pose))
                    controller.set_goal(Pose2D(.33,1.08,0.),limits=carry_limits(args.carry_profile))
                elif t-action_t>3.:
                    state='FAILED';event('failure',reason='lift_not_confirmed')
            if carry_started is not None and state in ('RETREAT','TURN','TRANSPORT') and not status.gripper.holding:
                state='FAILED';event('failure',reason='bottom_lost');command=None
            if t>75 and state not in ('COMPLETE','FAILED'):
                state='FAILED';event('failure',reason='time_budget');command=None
            try:
                if command is None:
                    status=robot.stop()
                else:
                    status=robot.drive(forward=max(-1.,min(1.,command.vx/max_speed)),right=max(-1.,min(1.,-command.vy/max_speed)),turn=max(-1.,min(1.,command.wz/max_turn)))
            except RuntimeError as exc:
                if str(exc)!='match inactif':raise
                status=robot.status()
                if not status.ended:raise
            if t>=last_log+.2 or status.ended:
                event('sample',pose=list(pose),pose_time=pose_time,holding=status.gripper.holding,
                      height=status.gripper.height_m,range_sample=range_sample,
                      command=None if command is None else [command.vx,command.vy,command.wz],
                      encoder_latest_subsampling_gaps=odom.gaps,
                      encoder_transport_missing_sequences=cache.dropped('wheel_encoders'))
                last_log=t
            time.sleep(.005)
        event('finished',pose=list(pose),holding=status.gripper.holding,completed=state=='COMPLETE',
              encoder_latest_subsampling_gaps=odom.gaps,
              encoder_transport_missing_sequences=cache.dropped('wheel_encoders'))
    return 0

if __name__=='__main__':sys.exit(main())

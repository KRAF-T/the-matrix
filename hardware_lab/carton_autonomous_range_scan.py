#!/usr/bin/env python3
"""Experimental SDK stack pickup from the nominal start using odometry and a range gate.

The nominal field map is an input. No supervisor pose or stone truth is read.
Ideal sensors and geometric grasp feedback remain simulation assumptions.
"""
import argparse
import json
import math
import os
import queue
import threading
from pathlib import Path
import sys
import time
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from match_sdk import MatchRobot
from autonomy.control import PoseController, MotionLimits
from autonomy.geometry import Pose2D
from autonomy.odometry import MecanumOdometry, WheelGeometry, integrate
from autonomy.imu import GyroHeading
from sensor_foundations.contracts import ImuSample, WheelEncoderSample


class SensorPump:
    """Preserve every delivered encoder and IMU sample; overflow is fatal."""
    def __init__(self, robot):
        self.queue = queue.Queue(maxsize=8192)
        self.error = None
        self.stream = robot.sensor_stream()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        try:
            for sample in self.stream.measurements():
                if isinstance(sample, (ImuSample, WheelEncoderSample)):
                    self.queue.put_nowait(sample)
        except BaseException as exc:
            self.error = exc

    def drain(self):
        if self.error is not None:
            raise RuntimeError('sensor pump failed') from self.error
        samples = []
        while True:
            try: samples.append(self.queue.get_nowait())
            except queue.Empty: break
        return sorted(samples, key=lambda x: x.metadata.acquisition_time_s)


def carry_limits(profile):
    if profile=='gentle':
        return MotionLimits(max_speed=.12,accel=.25,max_turn=.35,turn_accel=.6,
                            pos_tolerance=.012,yaw_tolerance=.025,min_speed=.01,min_turn=.025,settle_s=.25)
    if profile=='fast':
        return MotionLimits(max_speed=.35,accel=1.5,max_turn=1.2,turn_accel=3.,
                            pos_tolerance=.012,yaw_tolerance=.025,min_speed=.01,min_turn=.025,settle_s=.25)
    raise ValueError('unknown profile')


def retry_lateral_offset(index):
    """Two small, bounded probes around the range-scan centre."""
    if index not in (0, 1):
        raise ValueError('no more lateral retries')
    return (-.004, .004)[index]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--log',required=True);p.add_argument('--carry-profile',choices=['gentle','fast'],default='gentle')
    args=p.parse_args();team=os.environ['MATRIX_TEAM']
    if team!='yellow':raise ValueError('this experimental route is for yellow only')
    with open(args.log,'w') as log, MatchRobot(team,command_port=int(os.environ['MATRIX_COMMAND_PORT']),
            camera_port=int(os.environ['MATRIX_CAMERA_PORT']),timeout=10) as robot:
        pump=SensorPump(robot)
        odom=MecanumOdometry(WheelGeometry.from_configuration(robot.configuration))
        sim=robot.configuration['simulation'];max_speed=float(sim.get('robot_max_speed_m_s',.35));max_turn=float(sim.get('robot_max_turn_rad_s',1.6))
        pose=(0.,1.16,math.pi/2);pose_time=None;last_seq=None
        gyro=GyroHeading(robot.imu_mount,robot.gravity_m_s2 or 9.8);gyro_yaw=math.pi/2;last_imu_seq=None;gyro_time=None
        approach=MotionLimits(max_speed=.18,accel=.4,max_turn=.8,turn_accel=1.5,
                              pos_tolerance=.003,yaw_tolerance=.012,min_speed=.006,min_turn=.02,settle_s=.25)
        controller=PoseController(approach)
        # Back out of the starting area before swinging the extended jaws.
        state='CALIBRATE';controller.set_goal(Pose2D(0.,.90,math.pi/2),rotate_first=True)
        robot.ready();status=robot.wait_started(timeout=60,poll_interval=.01)
        range_sample=None;next_range=0.;last_log=-1.;action_t=0.;carry_started=None
        range_seq=None;scan_baseline=None;edge_high=None;scan_seen=False;center_y=None;final_steps=0;grasp_retries=0
        def event(kind, **values):
            log.write(json.dumps({'event':kind,'t':status.time_s,'state':state,**values})+'\n');log.flush()
        event('start',pose=list(pose),profile=args.carry_profile)
        while not status.ended:
            t=status.time_s
            for sample in pump.drain():
                if isinstance(sample, ImuSample):
                    if state=='CALIBRATE':gyro.observe_stationary(sample)
                    g=gyro.update(sample)
                    if g and state!='CALIBRATE':gyro_yaw+=g.dyaw_rad
                    gyro_time=sample.metadata.acquisition_time_s
                elif isinstance(sample, WheelEncoderSample):
                    inc=odom.update(sample)
                    if inc:
                        pose=integrate(pose,inc,heading_increment=math.atan2(math.sin(gyro_yaw-pose[2]),math.cos(gyro_yaw-pose[2])));pose_time=inc.time_s
            if t>=next_range:
                next_range=t+.08
                for item in robot.experimental_hardware_samples():
                    if item.get('id')=='front_range': range_sample=item
            command=None
            if state=='CALIBRATE' and t>=.7 and gyro.bias_samples>=3 and pose_time is not None:
                state='CLEAR_START';event('gyro_calibrated',bias_rad_s=gyro.bias,samples=gyro.bias_samples)
            if state in ('SCAN_HIGH','SCAN_LOW'):
                fresh=range_sample and t-float(range_sample['timestamp_s'])<.35
                if fresh and range_sample.get('sequence')!=range_seq:
                    range_seq=range_sample.get('sequence')
                    value=range_sample.get('distance_m')
                    visible=range_sample.get('status')=='valid' and value is not None and float(value)<scan_baseline+.045
                    if state=='SCAN_HIGH' and not visible:
                        edge_high=pose[1];state='SCAN_LOW';scan_seen=False
                        event('edge_high',estimate_y=edge_high,range_sample=range_sample)
                        controller.set_goal(Pose2D(pose[0],.78,0.),limits=scan_limits)
                    elif state=='SCAN_LOW':
                        scan_seen=scan_seen or visible
                        if scan_seen and not visible:
                            edge_low=pose[1];width=abs(edge_high-edge_low)
                            event('edge_low',estimate_y=edge_low,width_m=width,range_sample=range_sample)
                            if not .24<=width<=.42:
                                state='FAILED';event('failure',reason='edge_width')
                            else:
                                center_y=(edge_high+edge_low)/2;state='CENTER'
                                controller.set_goal(Pose2D(pose[0],center_y,0.),limits=scan_limits)
            if state in ('CLEAR_START','NAV','ALIGN','SCAN_HIGH','SCAN_LOW','CENTER','FINAL_STEP','NUDGE','RETREAT','TURN','TRANSPORT'):

                if pose_time is None or t-pose_time>.35 or gyro_time is None or t-gyro_time>.35:
                    robot.stop()
                else:
                    command,done=controller.step(Pose2D(*pose),t,pose_time=pose_time)
                    if done:
                        if state=='CLEAR_START':
                            event('start_cleared',pose=list(pose));state='NAV'
                            controller.set_goal(Pose2D(.50,1.08,0.),rotate_first=True,limits=approach)
                        elif state=='NAV':
                            # Scan before entering the jaw envelope: sweeping
                            # sideways at grasp distance can push the object.
                            event('waypoint_reached',pose=list(pose));state='RANGE_OBSERVE';action_t=t
                        elif state=='ALIGN':
                            fresh=range_sample and range_sample.get('status')=='valid' and t-float(range_sample['timestamp_s'])<.35
                            value=float(range_sample['distance_m']) if fresh else None
                            event('range_gate',pose=list(pose),fresh=bool(fresh),distance_m=value)
                            if fresh and .025<=value<=.30:
                                scan_baseline=value;scan_limits=MotionLimits(max_speed=.025,accel=.12,max_turn=.30,turn_accel=.6,pos_tolerance=.002,yaw_tolerance=.01,min_speed=.004,min_turn=.015,settle_s=.2)
                                state='SCAN_HIGH';range_seq=range_sample.get('sequence')
                                controller.set_goal(Pose2D(pose[0],1.32,0.),limits=scan_limits)
                                event('scan_started',baseline_m=value)
                            else:
                                state='FAILED';event('failure',reason='range_gate')
                        elif state in ('SCAN_HIGH','SCAN_LOW'):
                            state='FAILED';event('failure',reason='edge_not_found')
                        elif state in ('CENTER','FINAL_STEP','NUDGE'):
                            state='FINAL_RANGE';action_t=t;event('center_or_step_done',pose=list(pose))
                        elif state=='RETREAT':
                            event('retreat_done',pose=list(pose));state='TURN'
                            controller.set_goal(Pose2D(.33,1.08,.8),limits=carry_limits(args.carry_profile))
                        elif state=='TURN':
                            event('turn_done',pose=list(pose));state='TRANSPORT'
                            controller.set_goal(Pose2D(.10,.98,.8),limits=carry_limits(args.carry_profile))
                        else:
                            event('transport_done',pose=list(pose));state='COMPLETE'
                        command=None
            elif state=='RANGE_OBSERVE':
                fresh=range_sample and range_sample.get('status')=='valid' and t-float(range_sample['timestamp_s'])<.35
                value=float(range_sample['distance_m']) if fresh else None
                if fresh and t-action_t>=.2 and .10<=value<=.45:
                    scan_baseline=value;scan_limits=MotionLimits(max_speed=.025,accel=.12,max_turn=.30,turn_accel=.6,pos_tolerance=.002,yaw_tolerance=.01,min_speed=.004,min_turn=.015,settle_s=.2)
                    state='SCAN_HIGH';range_seq=range_sample.get('sequence')
                    controller.set_goal(Pose2D(pose[0],1.32,0.),limits=scan_limits)
                    event('scan_started',baseline_m=value)
                elif t-action_t>2.:
                    state='FAILED';event('failure',reason='range_observation')
            elif state=='FINAL_RANGE':
                fresh=range_sample and range_sample.get('status')=='valid' and t-float(range_sample['timestamp_s'])<.35
                value=float(range_sample['distance_m']) if fresh else None
                if fresh and .036<=value<=.054:
                    event('final_range',distance_m=value,pose=list(pose));robot.stop();status=robot.gripper('close');action_t=t;state='GRASP';event('close')
                elif fresh and .02<=value<=.30 and final_steps<12:
                    delta=max(-.03,min(.03,value-.045));final_steps+=1;state='FINAL_STEP'
                    controller.set_goal(Pose2D(pose[0]+delta,center_y,pose[2]),limits=MotionLimits(max_speed=.04,accel=.12,max_turn=.10,turn_accel=.3,pos_tolerance=.002,yaw_tolerance=.08,min_speed=.004,min_turn=0.,settle_s=.2))
                    event('final_step',distance_m=value,delta_m=delta)
                elif t-action_t>3 and not fresh:
                    state='FAILED';event('failure',reason='range_stale')
                elif fresh:
                    state='FAILED';event('failure',reason='range_outside_window')
            elif state=='GRASP':
                if status.gripper.holding:
                    event('grasp_confirmed',pose=list(pose));status=robot.gripper('lift');action_t=t;state='LIFT'
                elif t-action_t>1.0:
                    if grasp_retries<2:
                        offset=retry_lateral_offset(grasp_retries);grasp_retries+=1
                        status=robot.gripper('open');action_t=t;state='REOPEN'
                        event('grasp_retry',attempt=grasp_retries,lateral_offset_m=offset)
                    else:
                        state='FAILED';event('failure',reason='grasp_not_confirmed')
            elif state=='REOPEN' and t-action_t>=.3:
                state='NUDGE'
                controller.set_goal(Pose2D(pose[0],center_y+offset,pose[2]),limits=MotionLimits(max_speed=.012,accel=.10,max_turn=.1,turn_accel=.3,pos_tolerance=.001,yaw_tolerance=.08,min_speed=.002,min_turn=0.,settle_s=.2))
            elif state=='LIFT':
                if status.gripper.holding and status.gripper.height_m>=.064:
                    state='RETREAT';carry_started=t;event('lift_confirmed',pose=list(pose))
                    controller.set_goal(Pose2D(.33,1.08,0.),limits=carry_limits(args.carry_profile))
                elif t-action_t>3.:
                    state='FAILED';event('failure',reason='lift_not_confirmed')
            if carry_started is not None and state in ('RETREAT','TURN','TRANSPORT') and not status.gripper.holding:
                state='FAILED';event('failure',reason='bottom_lost');command=None
            if t>90 and state not in ('COMPLETE','FAILED'):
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
                      encoder_sequence_gaps=odom.gaps,imu_sequence_gaps=gyro.gaps)
                last_log=t
            time.sleep(.005)
        event('finished',pose=list(pose),holding=status.gripper.holding,completed=state=='COMPLETE',
              encoder_sequence_gaps=odom.gaps,imu_sequence_gaps=gyro.gaps)
    return 0

if __name__=='__main__':sys.exit(main())

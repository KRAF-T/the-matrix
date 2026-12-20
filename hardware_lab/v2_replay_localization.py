#!/usr/bin/env python3
"""Ablate localization on the same recorded inputs; not a closed-loop comparison."""
import argparse
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from sensor_foundations.contracts import CameraFrame, ImuSample, LidarScan, WheelEncoderSample
from sensor_foundations.recording import ReplaySensorSource, inspect_session, validate_session
from autonomy.estimator import EstimatorConfig,StateEstimator
from autonomy.field import YELLOW_START_POSE,team_landmarks
from autonomy.imu import GyroHeading
from autonomy.lidar import LidarPerception,LandmarkLocalizer
from autonomy.odometry import MecanumOdometry,WheelGeometry
from autonomy.vision import BeaconLocalizer,MarkerDetector,ROBOT_TAG_SIZE_M,STONE_MARKER_ID,STONE_MARKER_SIZE_M,stone_hypotheses
from hardware_lab.v2_onboard_landmarks import OnboardQuarryFix
from hardware_lab.v2_pose_metrics import calculate
from match_sdk.frames import world_to_team,world_yaw_to_team

MODES=('encoders','encoders_imu','encoders_imu_lidar','encoders_imu_lidar_beacon','encoders_imu_lidar_beacon_dropout','encoders_imu_lidar_onboard','encoders_imu_lidar_beacon_onboard')

def replay(session,team,mode,commands,init_end,history):
    info=inspect_session(session); config=info.get('configuration') or {}; source=ReplaySensorSource(session)
    odo=MecanumOdometry(WheelGeometry.from_configuration(config))
    gyro=GyroHeading((config.get('physical_provisional') or {}).get('imu_mount'))
    ec=EstimatorConfig(max_gyro_wait_s=0.0) if mode=='encoders' else EstimatorConfig()
    est=StateEstimator(YELLOW_START_POSE,odo,gyro,ec); lidar=LidarPerception(); landmarks=LandmarkLocalizer(team_landmarks(team))
    detector=MarkerDetector(); beacon=BeaconLocalizer(6 if team=='yellow' else 1); ci=0; last_sample=-1.; last_beacon=-1e9; last_onboard=-1e9
    onboard=OnboardQuarryFix();hi=0;target=None;excluded=set()
    fixes={'onboard_proposed':0,'onboard_accepted':0,'lidar_proposed':0,'lidar_accepted':0,'beacon_proposed':0,'beacon_accepted':0}; trajectory=[]; fix_events=[]; counts={}
    try:
        for m in source.measurements():
            t=m.metadata.acquisition_time_s; name=type(m).__name__; counts[name]=counts.get(name,0)+1
            while ci<len(commands) and commands[ci][0]<=t:
                est.set_commanded_stationary(commands[ci][1],commands[ci][0]); ci+=1
            while hi<len(history) and history[hi]['t']<=t:
                event=history[hi];hi+=1
                if event.get('kind')=='stack_target':target=event.get('quarry')
                elif event.get('kind')=='grasp_result' and event.get('success') and target:excluded.add(target)
            if isinstance(m,WheelEncoderSample): est.on_encoders(m)
            elif isinstance(m,ImuSample) and mode!='encoders':
                if t<=init_end: gyro.observe_stationary(m)
                est.on_imu(m)
            elif isinstance(m,LidarScan) and mode.startswith('encoders_imu_lidar'):
                lidar.process(m,est.pose_at)
                if t>=init_end:
                    pose=est.pose_at(t)
                    fix=landmarks.correction(lidar.outside_clusters,pose,est.sigma_xy,t,math.sqrt(est.var_yaw))
                    if fix:
                        fixes['lidar_proposed']+=1
                        fixes['lidar_accepted']+=int(est.apply_absolute(t,fix['x'],fix['y'],fix['yaw'],fix['sigma_xy'],fix['sigma_yaw'],direction=fix['direction']))
            elif isinstance(m,CameraFrame) and 'beacon' in mode and m.camera_id=='central' and m.metadata.valid and t-last_beacon>=.2 and not ('dropout' in mode and 20.0 <= t < 25.0):
                last_beacon=t
                cal=source.calibrations.get(m.camera_id)
                if cal:
                    gray=detector.decode(m)
                    for d in detector.detect(gray,cal,{beacon.tag_id:ROBOT_TAG_SIZE_M}):
                        fix=beacon.estimate(d,cal)
                        if not fix:continue
                        fixes['beacon_proposed']+=1
                        x,y,z=world_to_team((fix['x'],fix['y'],fix['z']),team)
                        yaw=world_yaw_to_team(fix['yaw'],team)
                        accepted=est.apply_absolute(t,x,y,yaw,fix['sigma_xy'],fix['sigma_yaw'])
                        fixes['beacon_accepted']+=int(accepted)
                        fix_events.append({'kind':'beacon','t':t,'accepted':accepted,'x':x,'y':y,'yaw':yaw,'z':z,'side_px':fix['side_px'],'reprojection_px':fix['reprojection_px']})
            elif isinstance(m,CameraFrame) and 'onboard' in mode and m.camera_id=='robot' and m.metadata.valid and t-last_onboard>=.2:
                last_onboard=t;cal=source.calibrations.get(m.camera_id)
                if cal:
                    gray=detector.decode(m); observations=[]
                    for d in detector.detect(gray,cal,{STONE_MARKER_ID:STONE_MARKER_SIZE_M}):
                        obs=stone_hypotheses(d,cal,m.camera_id,t,stats=detector.stats)
                        if obs is not None:observations.append(obs)
                    fix=onboard.observe(t,est.pose_at(t),observations,excluded)
                    if fix:
                        fixes['onboard_proposed']+=1
                        fixes['onboard_accepted']+=int(est.apply_absolute(t,fix['x'],fix['y'],fix['yaw'],fix['sigma_xy'],fix['sigma_yaw']))
            est.flush(t)
            if est.time>last_sample+.05:
                snap=est.snapshot().to_dict(); snap['kind']='estimate'; trajectory.append(snap); last_sample=est.time
    finally:source.close()
    return {'mode':mode,'counts':counts,'fixes':fixes,'gyro_bias':gyro.bias,'trajectory':trajectory,'fix_events':fix_events}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('case',type=Path);p.add_argument('--team',choices=('yellow','blue'),default='yellow');p.add_argument('--allow-sequence-gaps',action='store_true');a=p.parse_args()
    session=a.case/f'{a.team}.session'; errors=validate_session(session)
    info=inspect_session(session)
    closed_with_gaps=bool(info.get('measurement_counts')) and bool(info.get('sequence_discontinuities'))
    hard=[e for e in errors if not (a.allow_sequence_gaps and (e.endswith('sequence discontinuity') or (e=='session is incomplete' and closed_with_gaps)))]
    if hard: raise RuntimeError(f'session validation failed: {hard[:5]}')
    if errors:print(f'WARNING: session is not lossless ({len(info.get("sequence_discontinuities",[]))} recorded sequence discontinuities)',flush=True)
    events=[json.loads(l) for l in (a.case/f'{a.team}.jsonl').read_text().splitlines()]
    commands=[(x['t'],bool(x['stationary'])) for x in events if x.get('kind')=='command' and 'stationary' in x]
    history=sorted([x for x in events if x.get('kind') in ('stack_target','grasp_result') and 't' in x],key=lambda x:x['t'])
    init_end=next((x['t'] for x in events if x.get('kind')=='transition' and x.get('previous')=='INIT'),.5)
    truth=[json.loads(l) for l in (a.case/'truth.jsonl').read_text().splitlines()]
    summaries=[]
    for mode in MODES:
        print('REPLAY',mode,flush=True)
        result=replay(session,a.team,mode,commands,init_end,history); pose,errors=calculate(truth,result['trajectory'],a.team)
        summary={k:v for k,v in result.items() if k not in ('trajectory','fix_events')};summary['pose']=pose
        if 'dropout' in mode:
            accepted=next((x for x in result['fix_events'] if x['accepted'] and x['t']>=25.0),None)
            summary['visibility_experiment']={'suppressed_central_frames_s':[20.0,25.0],
                'first_accepted_fix_after_s':None if accepted is None else accepted['t'],
                'time_to_first_accepted_s':None if accepted is None else accepted['t']-25.0}
        summaries.append(summary)
        (a.case/f'{a.team}.{mode}.fixes.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in result['fix_events']))
        (a.case/f'{a.team}.{mode}.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in errors))
    (a.case/f'{a.team}.localization-ablation.json').write_text(json.dumps(summaries,indent=2));print(json.dumps(summaries,indent=2))

if __name__=='__main__':main()

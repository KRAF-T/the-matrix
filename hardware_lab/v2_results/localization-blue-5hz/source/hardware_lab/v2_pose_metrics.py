#!/usr/bin/env python3
"""Compare estimator logs to supervisor-only ground truth at matching timestamps."""
import bisect
import json
import math
from pathlib import Path
import statistics
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from match_sdk.frames import world_to_team, world_yaw_to_team


def wrap(x): return math.atan2(math.sin(x),math.cos(x))


def interpolate(truth, times, team, t, max_gap=.3):
    i=bisect.bisect_left(times,t)
    if i == 0 or i == len(times): return None
    a,b=truth[i-1],truth[i]
    dt=b['time_s']-a['time_s']
    if dt <= 0 or dt > max_gap: return None
    u=(t-a['time_s'])/dt
    p,q=a[team+'_godot'],b[team+'_godot']
    gx=p[0]+u*(q[0]-p[0]); gz=p[1]+u*(q[1]-p[1]); yaw=wrap(p[2]+u*wrap(q[2]-p[2]))
    x,y,_=world_to_team((-gz,-gx,0),team)
    return x,y,world_yaw_to_team(yaw,team)


def percentile(values,p):
    if not values:return None
    values=sorted(values)
    return values[round((len(values)-1)*p)]


def calculate(truth, events, team):
    truth=sorted(truth,key=lambda x:x['time_s']); times=[r['time_s'] for r in truth]
    errors=[]; gaps=0; speed_errors=[]
    for e in events:
        if e.get('kind')!='estimate': continue
        t=e.get('t'); pose=interpolate(truth,times,team,t) if t is not None else None
        if pose is None: gaps+=1; continue
        item={'t':t,'state':e.get('state'),'position_error_m':math.hypot(e['x']-pose[0],e['y']-pose[1]),
                       'yaw_error_deg':abs(math.degrees(wrap(e['yaw']-pose[2]))),
                       'sigma_xy_m':e.get('sigma_xy'),'slip_estimator':e.get('slip')}
        # A 0.2 s centred finite difference is deliberately reported as an
        # uncorrected tracking discrepancy, not an isolated controller defect.
        cmd=e.get('cmd'); before=interpolate(truth,times,team,t-.1); after=interpolate(truth,times,team,t+.1)
        if isinstance(cmd,list) and len(cmd)>=2 and before is not None and after is not None:
            wx=(after[0]-before[0])/.2; wy=(after[1]-before[1])/.2
            c,s=math.cos(pose[2]),math.sin(pose[2])
            vx,vy=c*wx+s*wy,-s*wx+c*wy
            item['velocity_tracking_error_m_s']=math.hypot(cmd[0]-vx,cmd[1]-vy)
            speed_errors.append(item['velocity_tracking_error_m_s'])
        errors.append(item)
    values=[e['position_error_m'] for e in errors]; yaw=[e['yaw_error_deg'] for e in errors]
    summary={'team':team,'matched_estimates':len(errors),'unmatched_estimates':gaps,
             'position_m':{'p50':percentile(values,.5),'p95':percentile(values,.95),'max':max(values) if values else None},
             'yaw_deg':{'p50':percentile(yaw,.5),'p95':percentile(yaw,.95),'max':max(yaw) if yaw else None},
             'velocity_tracking_m_s':{'p50':percentile(speed_errors,.5),'p95':percentile(speed_errors,.95),
                                      'samples':len(speed_errors),'window_s':.2,'delay_compensated':False}}
    return summary,errors


def main():
    root=Path(sys.argv[1]); truth=[json.loads(l) for l in (root/'truth.jsonl').read_text().splitlines()]
    result={'truth_samples':len(truth),'teams':{}}
    for team in ('yellow','blue'):
        events=[json.loads(l) for l in (root/f'{team}.jsonl').read_text().splitlines()]
        summary,errors=calculate(truth,events,team); result['teams'][team]=summary
        (root/f'{team}.pose-errors.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in errors))
    (root/'pose-metrics.json').write_text(json.dumps(result,indent=2)); print(json.dumps(result,indent=2))

if __name__=='__main__': main()

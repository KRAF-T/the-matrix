#!/usr/bin/env python3
"""Record real simulated sensor streams for same-trajectory localization ablations."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from hardware_lab.v2_baseline import sensor_config,ports_free
from sensor_foundations.recording import validate_session,inspect_session


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',required=True);p.add_argument('--seeds',type=int,nargs='+',default=[6]);p.add_argument('--profiles',nargs='+',choices=['nominal','stress','revd'],default=['nominal','stress']);p.add_argument('--camera-hz',type=int,default=5);p.add_argument('--camera-resolution',choices=['reduced','16mp'],default='reduced');p.add_argument('--team',choices=['yellow','blue'],default='yellow');a=p.parse_args()
    if not 1<=a.camera_hz<=10:p.error('camera-hz must be between 1 and 10')
    root=Path(a.out).resolve();root.mkdir(parents=True,exist_ok=False)
    files=['hardware_lab/v2_record_series.py','hardware_lab/v2_record_program.py','hardware_lab/v2_replay_localization.py','hardware_lab/v2_onboard_landmarks.py','hardware_lab/v2_pose_metrics.py','hardware_lab/v2_baseline.py','arena.gd','supervisor_bridge.gd','match_supervisor.py','autonomy/controller.py','autonomy/stack_match.py','autonomy/estimator.py','autonomy/vision.py','autonomy/configs/stack_fast.json','examples/configs/stack-fast-mirror-nominal.json','examples/configs/revd.json','dynamics_profiles.json']
    patch=subprocess.check_output(['git','diff','--binary'],cwd=ROOT)
    manifest={'revision':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),'tracked_patch_sha256':hashlib.sha256(patch).hexdigest(),'source_sha256':{s:hashlib.sha256((ROOT/s).read_bytes()).hexdigest() for s in files},'seeds':a.seeds,'profiles':a.profiles,'camera':f'central {a.camera_resolution} at {a.camera_hz} Hz, same for both teams','recorded_team':a.team,'limits':'non-lossless controller-side recording; validate sessions and sequence gaps, offline fixed-trajectory ablation is not closed-loop performance'}
    (root/'manifest.json').write_text(json.dumps(manifest,indent=2));(root/'tracked.patch').write_bytes(patch)
    for name in files:
        dst=root/'source'/name;dst.parent.mkdir(parents=True,exist_ok=True);dst.write_bytes((ROOT/name).read_bytes())
    results=[]
    for profile in a.profiles:
        for seed in a.seeds:
            for attempt in range(3):
                deadline=time.monotonic()+180
                while not ports_free():
                    if time.monotonic()>deadline:raise RuntimeError('ports remain in use')
                    time.sleep(5)
                base=f'{profile}_s{seed}';case=root/base;i=0
                while case.exists():i+=1;case=root/f'{base}_retry{i}'
                case.mkdir();settings=sensor_config(profile,seed)
                resolution=[4624,3472] if a.camera_resolution=='16mp' else [640,360]
                settings['simulation']['camera_profiles']['hawkeye_validation']={'resolution_px':resolution,'hz':a.camera_hz}
                settings['simulation']['cameras']['central']['profile']='hawkeye_validation'
                settings['simulation']['cameras']['central']['hz']=a.camera_hz
                (case/'sensors.json').write_text(json.dumps(settings,indent=2))
                def command(team):
                    common=['--config','autonomy/configs/stack_fast.json','--log',str(case/f'{team}.jsonl'),'--metrics',str(case/f'{team}.metrics.json')]
                    if team==a.team:return [sys.executable,'hardware_lab/v2_record_program.py',*common,'--record',str(case/f'{team}.session')]
                    return [sys.executable,'-m','autonomy.program',*common]
                cfg={'mode':'dual','yellow':command('yellow'),'blue':command('blue'),'command_port':29766,'camera_port':29765,'supervisor_port':29770,'headless':False,'dashboard':True,'engine_args':['--disable-vsync'],'godot_args':['--evaluation',f'--perf-log={case / "perf.jsonl"}'],'sensor_config':str(case/'sensors.json'),'final_score':True,'startup_timeout_wall_s':90,'match_timeout_wall_s':600,'evaluation_trace':str(case/'truth.jsonl')}
                (case/'supervisor.json').write_text(json.dumps(cfg,indent=2));print('START',profile,seed,attempt+1,flush=True)
                with (case/'supervisor.out').open('w') as stream:
                    proc=subprocess.Popen([sys.executable,'match_supervisor.py',str(case/'supervisor.json')],cwd=ROOT,stdout=stream,stderr=subprocess.STDOUT)
                    try: code=proc.wait(timeout=650)
                    except (KeyboardInterrupt,subprocess.TimeoutExpired):
                        proc.send_signal(__import__('signal').SIGINT)
                        try:proc.wait(timeout=10)
                        except subprocess.TimeoutExpired:proc.kill();proc.wait()
                        raise
                score=None
                for line in (case/'supervisor.out').read_text(errors='replace').splitlines():
                    try:item=json.loads(line)
                    except json.JSONDecodeError:continue
                    if item.get('event')=='score':score=item
                try:
                    validation=validate_session(case/f'{a.team}.session')
                    gaps=[e for e in validation if e.endswith('sequence discontinuity')]
                    info=inspect_session(case/f'{a.team}.session')
                    closed_with_gaps=bool(info.get('measurement_counts')) and bool(info.get('sequence_discontinuities'))
                    errors=[e for e in validation if not e.endswith('sequence discontinuity') and not (e=='session is incomplete' and closed_with_gaps)]
                    missing={'wheel_encoders','imu','lidar','central','robot'} - set(info.get('sensors',{}))
                    if missing:errors.append(f'missing recorded sensors: {sorted(missing)}')
                except Exception as exc:errors=[repr(exc)];gaps=[]
                metrics=json.loads((case/f'{a.team}.metrics.json').read_text()) if (case/f'{a.team}.metrics.json').exists() else {}
                recording=metrics.get('recording',{})
                status=('lossy_closed' if gaps else 'complete') if code==0 and score and not errors and not recording.get('dropped') and not recording.get('error') and recording.get('written',0)>0 else 'failed'
                row={'profile':profile,'seed':seed,'case':case.name,'status':status,'exit':code,'score':score,'validation_errors':errors,'sequence_gap_events':len(gaps),'recording':recording}
                results.append(row);(root/'summary.json').write_text(json.dumps(results,indent=2));print('DONE',json.dumps(row),flush=True)
                if status in ('complete','lossy_closed'):break
    return 0 if all(any(r['profile']==p and r['seed']==s and r['status'] in ('complete','lossy_closed') for r in results) for p in a.profiles for s in a.seeds) else 1

if __name__=='__main__':sys.exit(main())

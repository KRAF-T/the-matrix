#!/usr/bin/env python3
"""Paired V2 camera-only vs camera+TF-Luna coarse gate stack strategy, with supervisor-only truth."""
import argparse
import hashlib
import json
from pathlib import Path
import socket
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from hardware_lab.v2_baseline import sensor_config, ports_free


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--out',required=True)
    p.add_argument('--seeds',type=int,nargs='+',default=[6,7,8]); p.add_argument('--profiles',nargs='+',choices=['nominal','stress','revd'],default=['nominal'])
    p.add_argument('--resume',action='store_true'); a=p.parse_args()
    root=Path(a.out).resolve()
    if a.resume:
        if not (root/'manifest.json').exists(): p.error('missing manifest')
    else: root.mkdir(parents=True,exist_ok=False)
    paths=['hardware_lab/v2_tfluna_series.py','hardware_lab/v2_baseline.py','hardware_lab/v2_tfluna_stack.py',
           'hardware_lab/range_stack_strategy.py','hardware_lab/match_sensors.gd','hardware_lab/directional_sensor.gd',
           'hardware_lab/multizone_sensor.gd','hardware_lab/contact_sensor.gd','hardware_lab/configs/v2_tfluna_stack.json',
           'hardware_lab/configs/v2_tf_luna_tof_ideal.json','autonomy/configs/stack_fast.json',
           'autonomy/stack_match.py','autonomy/controller.py','autonomy/control.py','arena.gd','match_bridge.gd',
           'supervisor_bridge.gd','match_supervisor.py','dynamics_profiles.json',
           'examples/configs/stack-fast-mirror-nominal.json','examples/configs/revd.json']
    patch=subprocess.check_output(['git','diff','--binary'],cwd=ROOT)
    manifest={'revision':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
              'patch_sha256':hashlib.sha256(patch).hexdigest(),
              'source_sha256':{s:hashlib.sha256((ROOT/s).read_bytes()).hexdigest() for s in paths},
              'seeds':a.seeds,'profiles':a.profiles,'assignments':['yellow','blue'],
              'comparison':'stack_fast camera/odometry versus v2_tfluna_stack camera + idealised TF-Luna coarse gate; both teams receive identical sensors',
              'limits':'TF-Luna model 0.2 m minimum; ToF point-rays not optical histogram; partial scoring; supervisor-only ground truth'}
    if a.resume:
        if json.loads((root/'manifest.json').read_text())!=manifest: raise RuntimeError('source/config mismatch')
    else:
        (root/'manifest.json').write_text(json.dumps(manifest,indent=2)); (root/'tracked.patch').write_bytes(patch)
        for path in paths:
            dst=root/'source'/path; dst.parent.mkdir(parents=True,exist_ok=True); dst.write_bytes((ROOT/path).read_bytes())
    summary=root/'summary.json'; rows=json.loads(summary.read_text()) if summary.exists() else []
    done={(r['profile'],r['seed'],r['variant_team']) for r in rows if r['status']=='complete'}
    for profile in a.profiles:
        for seed in a.seeds:
            for variant in ('yellow','blue'):
                if (profile,seed,variant) in done: continue
                for attempt in range(3):
                    deadline=time.monotonic()+180
                    while not ports_free():
                        if time.monotonic()>deadline: raise RuntimeError('ports remain in use')
                        time.sleep(5)
                    base=f'{profile}_s{seed}_{variant}'; case=root/base; i=0
                    while case.exists(): i+=1; case=root/f'{base}_retry{i}'
                    case.mkdir()
                    sensors=sensor_config(profile,seed)
                    template=json.loads((ROOT/'hardware_lab/configs/v2_tf_luna_tof_ideal.json').read_text())
                    sensors['simulation']['experimental_hardware']=template['simulation']['experimental_hardware']
                    (case/'sensors.json').write_text(json.dumps(sensors,indent=2))
                    def command(team):
                        conf='hardware_lab/configs/v2_tfluna_stack.json' if team==variant else 'autonomy/configs/stack_fast.json'
                        return [sys.executable,'-m','autonomy.program','--config',conf,'--log',str(case/f'{team}.jsonl'),'--metrics',str(case/f'{team}.metrics.json')]
                    cfg={'mode':'dual','yellow':command('yellow'),'blue':command('blue'),
                         'command_port':29766,'camera_port':29765,'supervisor_port':29770,
                         'headless':False,'dashboard':True,'engine_args':['--disable-vsync'],
                         'godot_args':['--evaluation','--experimental-range-sensors',f'--perf-log={case / "perf.jsonl"}'],
                         'sensor_config':str(case/'sensors.json'),'final_score':True,'startup_timeout_wall_s':90,
                         'match_timeout_wall_s':400,'evaluation_trace':str(case/'truth.jsonl')}
                    (case/'supervisor.json').write_text(json.dumps(cfg,indent=2))
                    print('START',profile,seed,variant,'attempt',attempt+1,flush=True)
                    with (case/'supervisor.out').open('w') as stream:
                        proc=subprocess.Popen([sys.executable,'match_supervisor.py',str(case/'supervisor.json')],cwd=ROOT,stdout=stream,stderr=subprocess.STDOUT)
                        try: code=proc.wait(timeout=450)
                        except (KeyboardInterrupt,subprocess.TimeoutExpired):
                            proc.terminate()
                            try: proc.wait(timeout=10)
                            except subprocess.TimeoutExpired: proc.kill(); proc.wait()
                            raise
                    score=None
                    for line in (case/'supervisor.out').read_text(errors='replace').splitlines():
                        try: record=json.loads(line)
                        except json.JSONDecodeError: continue
                        if record.get('event')=='score': score=record
                    status='complete' if code==0 and score is not None and (case/'truth.jsonl').stat().st_size>0 else 'failed'
                    row={'profile':profile,'seed':seed,'variant_team':variant,'status':status,'exit':code,'case':case.name,'score':score}
                    rows.append(row); summary.write_text(json.dumps(rows,indent=2))
                    print('DONE',json.dumps(row),flush=True)
                    if status=='complete': break
    return int(any((p,s,t) not in {(x['profile'],x['seed'],x['variant_team']) for x in rows if x['status']=='complete'} for p in a.profiles for s in a.seeds for t in ('yellow','blue')))

if __name__=='__main__': sys.exit(main())

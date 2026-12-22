#!/usr/bin/env python3
"""Run and archive the low-load 3-D cardboard rigid-body experiment."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
SCRIPT=ROOT/'hardware_lab/carton_physics_bench.gd'
DEFAULT=ROOT/'hardware_lab/configs/carton_physics.json'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check_config(cfg):
    for key in ('mass_values_kg','friction_values','acceleration_values_m_s2','rotation_values_rad_s'):
        if not cfg.get(key) or not all(isinstance(v,(int,float)) and math.isfinite(v) and v>=0 for v in cfg[key]):
            raise ValueError(f'{key} must contain nonnegative values')
    if any(v<=0 for v in cfg['mass_values_kg']):raise ValueError('mass must be positive')
    if any(v>1 for v in cfg['friction_values']) or any(not isinstance(v,(int,float)) or not math.isfinite(v) or not 0<=v<=1 for v in cfg.get('support_friction_values',[])):
        raise ValueError('friction must be between zero and one')
    if len(cfg.get('stone_size_m',[]))!=3 or any(v<=0 for v in cfg['stone_size_m']):raise ValueError('invalid stone dimensions')
    if not 1<=cfg['sample_hz']<=cfg['physics_hz'] or cfg['physics_hz']%cfg['sample_hz']:
        raise ValueError('sample rate must divide physics rate')
    if cfg['settle_s']<=0 or cfg['duration_s']<=0:raise ValueError('durations must be positive')


def run_case(out, config, label):
    config_file=out/f'{label}.json';config_file.write_text(json.dumps(config,indent=2)+'\n')
    data=out/f'{label}.jsonl'; log=out/f'{label}.godot.log'
    command=['godot','--headless','--path',str(ROOT),'--log-file',str(log),'--fixed-fps',str(config['physics_hz']),
             '--script','res://hardware_lab/carton_physics_bench.gd','--',f'--carton-config={config_file}',f'--carton-output={data}']
    started=time.monotonic()
    with (out/f'{label}.stdout.log').open('w') as stream:
        proc=subprocess.run(command,cwd=ROOT,stdout=stream,stderr=subprocess.STDOUT,timeout=600)
    if proc.returncode!=0 or not data.exists():raise RuntimeError(f'{label} failed; see {log}')
    results=[]; sample_count={}; positions={}
    for line in data.open():
        item=json.loads(line)
        if item['kind']=='result':results.append(item)
        elif item['kind']=='sample':
            sample_count[item['trial']]=sample_count.get(item['trial'],0)+1
            positions.setdefault(item['trial'],[]).append(item['support_position_m'])
    support_count=len(config.get('support_friction_values',[])) or 1
    expected=len(config['mass_values_kg'])*len(config['friction_values'])*support_count*(len(config['acceleration_values_m_s2'])+len(config['rotation_values_rad_s'])+1)
    if len(results)!=expected or len(sample_count)!=expected:raise RuntimeError(f'{label}: got {len(results)} trials, expected {expected}')
    if any(not x['settled_ok'] or not x['settled_free'] for x in results):raise RuntimeError(f'{label}: at least one stack did not settle as three free bodies')
    if any(sample_count[x['trial']]<2 for x in results):raise RuntimeError(f'{label}: incomplete pose data')
    moving=[x for x in results if x['accel_m_s2']>0]
    if not moving or any(abs(positions[x['trial']][-1][2]-positions[x['trial']][0][2])<.1 for x in moving):
        raise RuntimeError(f'{label}: commanded support did not move')
    static=[x for x in results if x['accel_m_s2']==0 and x['peak_turn_rad_s']==0]
    if static and any(max(x['max_stack_shear_m'])>.01 or x['fallen'] for x in static):
        raise RuntimeError(f'{label}: stationary control unstable')
    return {'label':label,'trials':len(results),'samples':sum(sample_count.values()),'elapsed_wall_s':time.monotonic()-started,
            'config_sha256':digest(config_file),'data_sha256':digest(data),'command':command,'results':results}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',required=True);p.add_argument('--config',type=Path,default=DEFAULT);a=p.parse_args()
    cfg=json.loads(a.config.read_text());check_config(cfg);out=Path(a.out).resolve();out.mkdir(parents=True,exist_ok=False)
    controls=dict(cfg,mass_values_kg=[cfg['nominal_stone_mass_kg']],friction_values=[0.02],
                  acceleration_values_m_s2=[0.,5.],rotation_values_rad_s=[1.2],combined_acceleration_m_s2=5.)
    controls.pop('support_friction_values',None)
    script_copy=out/'carton_physics_bench.gd';script_copy.write_bytes(SCRIPT.read_bytes())
    runner_copy=out/'run_carton_physics.py';runner_copy.write_bytes(Path(__file__).read_bytes())
    patch=subprocess.check_output(['git','diff','--binary'],cwd=ROOT);(out/'tracked.patch').write_bytes(patch)
    manifest={'git_revision':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
              'tracked_patch_sha256':hashlib.sha256(patch).hexdigest(),'script_sha256':digest(script_copy),
              'runner_sha256':digest(runner_copy),'source_config_sha256':digest(a.config),
              'godot_version':subprocess.check_output(['godot','--version'],text=True).strip(),
              'method':'three unfrozen rigid bodies on an imposed-motion support, contact friction is hypothetical',
              'limitations':['no pinch or robot chassis','no cardboard deformation, crushing or calibrated contact','no validated physical friction','no optical sensor or match scoring']}
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print('START controls',flush=True);c=run_case(out,controls,'controls')
    extreme=next((x for x in c['results'] if x['accel_m_s2']==5.0 and x['peak_turn_rad_s']==0),None)
    if not extreme or max(extreme['max_stack_shear_m'])<.01:
        raise RuntimeError('extreme low-friction control did not demonstrate relative motion')
    print('START sweep',flush=True);s=run_case(out,cfg,'sweep')
    result={'controls':c,'sweep':s};(out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print('DONE',json.dumps({'controls':c['trials'],'sweep':s['trials'],'samples':s['samples']}),flush=True)

if __name__=='__main__':main()

#!/usr/bin/env python3
"""Run reproducible collision checks over robot engines, ticks and carton assumptions."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from hardware_lab.run_carton_push_checks import check


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',required=True,type=Path);a=p.parse_args()
    out=a.out.resolve();out.mkdir(parents=True,exist_ok=False)
    results=[]
    for engine in ('godot','jolt'):
        for hz in (120,240):
            for mass in (.06,.09,.12):
                for mu in (.2,.4,.6):
                    for rotation in (False,True):
                        name=f'{engine}-{hz}-{mass:.2f}-{mu:.1f}-'+('rotation' if rotation else 'translation')
                        script='carton_rotate_obstacle_bench.gd' if rotation else 'carton_push_bench.gd'
                        binary=str(ROOT/'hardware_lab/godot_jolt.py') if engine=='jolt' else 'godot'
                        cmd=[binary,'--headless','--path',str(ROOT),'--log-file',str(out/f'{name}.godot.log'),
                             '--fixed-fps',str(hz),'--script','res://hardware_lab/'+script,'--','--physics',
                             '--experimental-stack-gripper',f'--hz={hz}',f'--mass={mass}',f'--mu={mu}',
                             f'--out={out / (name+".jsonl")}']
                        if not rotation:cmd.append('--scenarios=flat,end_on,carried_flat,carried_trapped,wall')
                        proc=subprocess.run(cmd,cwd=ROOT,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=60)
                        (out/f'{name}.stdout.log').write_text(proc.stdout)
                        if proc.returncode or 'SCRIPT ERROR' in proc.stdout:raise RuntimeError(f'{name} failed; see log')
                        data=out/f'{name}.jsonl';rows=[json.loads(line) for line in data.read_text().splitlines()]
                        subset=rows if rotation else [r for r in rows if r.get('scenario') in ('carried_flat','carried_trapped','wall')]
                        result=check(subset,rotation)
                        if not rotation:
                            for kind in ('flat','end_on'):
                                item=next(x for x in rows if x['kind']=='result' and x['scenario']==kind)
                                if not item['carton_free'] or item['carton_travel_m']<.10:
                                    raise ValueError(f'{name}: failed to push free carton: {item}')
                                result[kind]=item
                        results.append({'engine':engine,'hz':hz,'mass_kg':mass,'friction_assumed':mu,
                                        'test':'rotation' if rotation else 'translation','command':cmd,
                                        'jolt_job_warning':'Jolt Physics job system exceeded' in proc.stdout,'results':result})
                    print(f'PASS {engine} {hz} Hz, carton {mass:.2f} kg, friction {mu:.1f}',flush=True)
    names=['arena.gd','gripper.gd','drivetrain.gd','mecanum.gd','project.godot','hardware_lab/stack_gripper.gd',
           'hardware_lab/godot_jolt.py','hardware_lab/carton_push_bench.gd','hardware_lab/carton_rotate_obstacle_bench.gd',
           'hardware_lab/run_carton_push_checks.py','hardware_lab/run_carton_push_matrix.py']
    for name in names:
        dst=out/'source'/name;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,dst)
    patch=subprocess.check_output(['git','diff','--binary'],cwd=ROOT);(out/'tracked.patch').write_bytes(patch)
    (out/'summary.json').write_text(json.dumps(results,indent=2)+'\n')
    files={str(f.relative_to(out)):hashlib.sha256(f.read_bytes()).hexdigest() for f in out.rglob('*') if f.is_file()}
    manifest={'git_revision':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
              'godot_version':subprocess.check_output(['godot','--version'],text=True).strip(),
              'carton_masses_kg':[.06,.09,.12],'friction_assumed':[.2,.4,.6],
              'limitations':['robot kinematic; reduced mass approximates contact impulse without recoil','12 N assumed force cap, not measured','boxes rigid; contacts uncalibrated'],
              'files_sha256':files}
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(f'{len(results)} contact runs passed')
    return 0

if __name__=='__main__':sys.exit(main())

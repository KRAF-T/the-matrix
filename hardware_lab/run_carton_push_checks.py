#!/usr/bin/env python3
"""Run bounded contact regressions for free, trapped and fixed obstacles."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]


def check(rows, rotation):
    results={r['scenario']:r for r in rows if r.get('kind')=='result'}
    expected={'rotate','rotate_wall'} if rotation else {'carried_flat','carried_trapped','wall'}
    if set(results)!=expected:raise ValueError(f'missing/extra results: {set(results)}')
    if rotation:
        free,wall=results['rotate'],results['rotate_wall']
        if not (free['carton_free'] and free['carton_travel_m']>.03 and abs(free['yaw_rad'])>1.5):
            raise ValueError(f'free carton blocks rotation: {free}')
        if not (abs(wall['yaw_rad'])<.6 and wall['stall_s']>=0):
            raise ValueError(f'fixed obstacle does not block rotation: {wall}')
    else:
        free,trapped,wall=(results[k] for k in ('carried_flat','carried_trapped','wall'))
        if not (free['payload_acquired'] and free['payload_still_held'] and free['carton_free'] and free['carton_travel_m']>.20 and free['robot_travel_m']>.30):
            raise ValueError(f'free carton blocks carried payload: {free}')
        if not (trapped['payload_acquired'] and trapped['robot_travel_m']<.30 and trapped['stall_s']>=0):
            raise ValueError(f'trapped carton not blocked: {trapped}')
        # With the open jaws and this wall geometry, first contact is about
        # 0.14 m from the start. Do not accept the chassis overlapping the wall.
        if not wall['robot_travel_m']<.17:
            raise ValueError(f'robot penetrated the fixed wall: {wall}')
    return results


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',required=True,type=Path);args=p.parse_args()
    out=args.out.resolve();out.mkdir(parents=True,exist_ok=False)
    results=[]
    for engine in ('godot','jolt'):
        for hz in (120,240):
            for rotation in (False,True):
                label=f'{engine}-{hz}-'+('rotation' if rotation else 'translation')
                script='carton_rotate_obstacle_bench.gd' if rotation else 'carton_push_bench.gd'
                binary=str(ROOT/'hardware_lab/godot_jolt.py') if engine=='jolt' else 'godot'
                cmd=[binary,'--headless','--path',str(ROOT),'--log-file',str(out/f'{label}.godot.log'),
                     '--fixed-fps',str(hz),'--script','res://hardware_lab/'+script,'--','--physics',
                     '--experimental-stack-gripper',f'--hz={hz}',f'--out={out / (label+".jsonl")}']
                if not rotation:cmd.append('--scenarios=carried_flat,carried_trapped,wall')
                proc=subprocess.run(cmd,cwd=ROOT,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=60)
                (out/f'{label}.stdout.log').write_text(proc.stdout)
                if proc.returncode or 'SCRIPT ERROR' in proc.stdout:raise RuntimeError(f'{label} failed; see log')
                data=out/f'{label}.jsonl'
                rows=[json.loads(line) for line in data.read_text().splitlines()]
                result=check(rows,rotation)
                results.append({'engine':engine,'hz':hz,'test':'rotation' if rotation else 'translation','command':cmd,'results':result})
                print(f'PASS {label}',flush=True)
    for engine in ('godot', 'jolt'):
        for hz in (120, 240):
            label = f'{engine}-{hz}-wall-slide'
            binary = str(ROOT/'hardware_lab/godot_jolt.py') if engine == 'jolt' else 'godot'
            cmd = [binary, '--headless', '--path', str(ROOT), '--log-file', str(out/f'{label}.godot.log'),
                   '--fixed-fps', str(hz), '--script', 'res://tests/carton_wall_slide.gd', '--', '--physics', f'--hz={hz}']
            proc = subprocess.run(cmd, cwd=ROOT, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
            (out/f'{label}.stdout.log').write_text(proc.stdout)
            if proc.returncode or 'SCRIPT ERROR' in proc.stdout:
                raise RuntimeError(f'{label} failed; see log')
            print(f'PASS {label}', flush=True)
    names=['arena.gd','gripper.gd','drivetrain.gd','mecanum.gd','project.godot','hardware_lab/stack_gripper.gd',
           'hardware_lab/godot_jolt.py','hardware_lab/carton_push_bench.gd','hardware_lab/carton_rotate_obstacle_bench.gd',
           'hardware_lab/run_carton_push_checks.py','tests/carton_wall_slide.gd']
    for name in names:
        dst=out/'source'/name;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,dst)
    patch=subprocess.check_output(['git','diff','--binary'],cwd=ROOT);(out/'tracked.patch').write_bytes(patch)
    (out/'summary.json').write_text(json.dumps(results,indent=2)+'\n')
    files={str(f.relative_to(out)):hashlib.sha256(f.read_bytes()).hexdigest() for f in out.rglob('*') if f.is_file()}
    manifest={'git_revision':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
              'godot_version':subprocess.check_output(['godot','--version'],text=True).strip(),
              'limitations':['robot kinematic; reduced mass approximates contact impulse without recoil','12 N assumed force cap, not measured','boxes rigid; contacts uncalibrated'],
              'files_sha256':files}
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(f'{len(results)} contact checks and 4 wall-slide checks passed')
    return 0

if __name__=='__main__':sys.exit(main())

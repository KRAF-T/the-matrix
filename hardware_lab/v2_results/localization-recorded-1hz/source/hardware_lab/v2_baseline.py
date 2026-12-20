#!/usr/bin/env python3
"""Mirrored V2 baseline; archival manifest and resumable failed attempts."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import socket
import subprocess
import sys
import time
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from validation.control_loop_matches import run_once


def sensor_config(profile, seed):
    cfg = json.loads((ROOT / 'examples/configs/stack-fast-mirror-nominal.json').read_text())
    cfg['simulation']['random_seed'] = seed
    cfg['simulation']['dynamics_profile'] = profile
    if profile != 'nominal':
        # Do not silently override the declared stress / Rev D motor model.
        cfg['simulation'].pop('dynamics_overrides', None)
    if profile == 'revd':
        revd = json.loads((ROOT / 'examples/configs/revd.json').read_text())
        for key in ('wheel_radius_m', 'wheel_order', 'wheel_half_track_m', 'wheel_half_wheelbase_m', 'chassis_dimensions_godot_m', 'provenance'):
            cfg['physical_provisional'][key] = copy.deepcopy(revd['physical_provisional'][key])
        cfg['simulation']['encoder_ticks_per_revolution'] = revd['simulation']['encoder_ticks_per_revolution']
    return cfg


def ports_free():
    opened = []
    try:
        for port in (29765, 29766, 29767, 29768, 29770):
            sock = socket.socket(); opened.append(sock); sock.bind(('127.0.0.1', port))
        return True
    except OSError:
        return False
    finally:
        for sock in opened: sock.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', required=True)
    p.add_argument('--seeds', type=int, nargs='+', default=[6, 7, 8])
    p.add_argument('--profiles', nargs='+', choices=('nominal','stress','revd'), default=['nominal','stress','revd'])
    p.add_argument('--resume', action='store_true')
    args = p.parse_args()
    root = Path(args.out).resolve()
    if args.resume:
        if not (root/'manifest.json').exists(): p.error('manifest missing')
    else:
        root.mkdir(parents=True, exist_ok=False)
    paths = ['hardware_lab/v2_baseline.py','arena.gd','gripper.gd','revd_drivetrain.gd','dynamics_profiles.json',
             'autonomy/stack_match.py','autonomy/configs/stack_fast.json','autonomy/control.py',
             'autonomy/controller.py','match_supervisor.py','validation/control_loop_matches.py',
             'examples/configs/stack-fast-mirror-nominal.json','examples/configs/revd.json']
    patch = subprocess.check_output(['git','diff','--binary'], cwd=ROOT)
    manifest = {'revision': subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
                'tracked_patch_sha256': hashlib.sha256(patch).hexdigest(),
                'sha256': {p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in paths},
                'seeds': args.seeds, 'profiles': args.profiles,
                'assignment':'identical stack_fast controllers in yellow and blue, both active',
                'notes':'scores partial; stress/Revd do not inherit nominal wheel-speed override; all physical parameters provisional'}
    if args.resume:
        if json.loads((root/'manifest.json').read_text()) != manifest: raise RuntimeError('source/configuration mismatch')
    else:
        (root/'manifest.json').write_text(json.dumps(manifest,indent=2))
        (root/'tracked.patch').write_bytes(patch)
        for path in paths:
            dest=root/'source'/path; dest.parent.mkdir(parents=True,exist_ok=True); dest.write_bytes((ROOT/path).read_bytes())
    summary=root/'summary.json'; rows=json.loads(summary.read_text()) if summary.exists() else []
    done={(x['profile'],x['seed']) for x in rows if x['status']=='complete'}
    for profile in args.profiles:
        for seed in args.seeds:
            if (profile,seed) in done: continue
            for retry in range(4):
                deadline=time.monotonic()+180
                while not ports_free():
                    if time.monotonic()>deadline: raise RuntimeError('ports not released')
                    time.sleep(5)
                base=f'{profile}_s{seed}'; case=root/base; n=0
                while case.exists(): n+=1; case=root/f'{base}_retry{n}'
                case.mkdir(); sensor=case/'sensors.json'; sensor.write_text(json.dumps(sensor_config(profile,seed),indent=2))
                namespace=SimpleNamespace(mode='dual', strategy_config='autonomy/configs/stack_fast.json',
                    legacy_program=False, port=29766,engine_arg=['--disable-vsync'],godot_arg=['--evaluation'],
                    sensor_config=str(sensor), hold=False, root=str(ROOT))
                print('START',profile,seed,'attempt',retry+1,flush=True)
                try:
                    result=run_once(case,namespace)
                    status='complete' if result['returncode']==0 and result['score'] else 'failed'
                except subprocess.TimeoutExpired as exc:
                    result={'exception':repr(exc)}; status='failed'
                row={'profile':profile,'seed':seed,'case':case.name,'status':status,'result':result}
                rows.append(row); summary.write_text(json.dumps(rows,indent=2))
                print('DONE',profile,seed,status, result.get('score'),flush=True)
                if status=='complete': break
            else:
                print('ABANDON',profile,seed,flush=True)
    return int(any((profile,seed) not in {(x['profile'],x['seed']) for x in rows if x['status']=='complete'}
                   for profile in args.profiles for seed in args.seeds))

if __name__ == '__main__': sys.exit(main())

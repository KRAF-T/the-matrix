"""Durées passées dans chaque état du contrôleur, prises et déposes.
Usage : python3 phases.py <racine> <chemin/controller.jsonl> [...]
Exemple : python3 docs/robot-design-exploration-001/tools/phases.py runs series/m4/yellow/controller.jsonl
"""
import json, sys, collections, os
def analyse(path, end=100.0):
    trans=[]; grasps=[]; releases=[]; fails=[]; holds=[]; matchend=None; replans=0
    for l in open(path):
        r=json.loads(l); k=r['kind']
        if k=='transition': trans.append((r['t'], r['previous'], r['state'], r.get('reason','')))
        elif k=='grasp_result': grasps.append((round(r['t'],1), r['success'], r.get('detail')))
        elif k=='release': releases.append((round(r['t'],1), r.get('level'), r.get('in_zone'), r.get('fully_in_zone')))
        elif k=='failure': fails.append((round(r['t'],1), r.get('state'), r.get('kind_') or r.get('detail') or r.get('reason')))
        elif k in ('hold_start',): holds.append(round(r['t'],1))
        elif k=='replan': replans+=1
    dur=collections.OrderedDict()
    cur='INIT'; t0=0.0
    for t,prev,st,_ in trans:
        dur[prev]=dur.get(prev,0)+t-t0; cur=st; t0=t
    stop_t = t0 if cur=='SAFE_STOP' else None
    if cur!='SAFE_STOP': dur[cur]=dur.get(cur,0)+end-t0
    return dict(dur={k:round(v,1) for k,v in dur.items()}, grasps=grasps, releases=releases, fails=fails, holds=len(holds), replans=replans, final=cur, stop_t=None if stop_t is None else round(stop_t,1))
root=sys.argv[1]
for name in sys.argv[2:]:
    p=os.path.join(root,name)
    try: a=analyse(p)
    except Exception as e: print(name, 'ERR', e); continue
    print('==',name); 
    for k,v in a.items(): print('  ',k,v)

#!/usr/bin/env python3
"""Summarize paired matches; incomplete trials remain visible, never zero-filled."""
import json
from pathlib import Path
import statistics
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from hardware_lab.v2_pose_metrics import calculate
root=Path(sys.argv[1]); manifest=json.loads((root/'manifest.json').read_text())
rows=json.loads((root/'summary.json').read_text()) if (root/'summary.json').exists() else []
is_luna='v2_tfluna_stack' in manifest['comparison']
sensor_label='TF-Luna en amont' if is_luna else 'ToF au dernier segment'
lines=[f'# V2 : caméra seule contre caméra et {sensor_label}', '',
       f"{sum(r['status']=='complete' for r in rows)}/{len(manifest['seeds'])*len(manifest['profiles'])*2} matchs appariés terminés ; trois graines et inversion des rôles si la série est complète. Les deux robots ont les mêmes capteurs physiques simulés ; seule la variante utilise le capteur annoncé.", '',
       '| Profil | Graine | Variante | Score variante / témoin | Prises au premier essai variante / témoin | Approche→prise médiane s variante / témoin | Erreur pose p95 cm variante / témoin | Écart vitesse p95 m/s variante / témoin | Ticks collision pierre variante / témoin |',
       '|---|---:|---|---:|---:|---:|---:|---:|---:|']
for row in rows:
    if row['status']!='complete':continue
    case=root/row['case']; variant=row['variant_team']; other='blue' if variant=='yellow' else 'yellow'; score=row['score']
    truth=[json.loads(line) for line in (case/'truth.jsonl').read_text().splitlines()]
    def data(team):
        events=[json.loads(line) for line in (case/f'{team}.jsonl').read_text().splitlines()]
        grasps=[e for e in events if e.get('kind')=='grasp_result' and e.get('attempt') == 1]
        starts=[]; durations=[]
        for e in events:
            if e.get('kind')!='transition':continue
            if e.get('state')=='APPROACH': starts.append(e['t'])
            elif e.get('state')=='GRASP' and starts:
                durations.append(e['t']-starts[-1]); starts.clear()
            elif e.get('state') in ('RETURN','SAFE_STOP','TARGET_SELECTION'):
                starts.clear()
        pose, errors=calculate(truth,events,team)
        (case/f'{team}.pose-errors.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in errors))
        p95=pose['position_m']['p95']; ticks=(score.get('collision_ticks') or {}).get(team,{}).get('stone')
        return {'grasp':f"{sum(bool(e.get('success')) for e in grasps)}/{len(grasps)}",'duration':statistics.median(durations) if durations else None,
                'p95_cm':100*p95 if p95 is not None else None,'track_p95':pose['velocity_tracking_m_s']['p95'],'ticks':ticks, 'pose':pose}
    v,r=data(variant),data(other)
    (case/'pose-metrics.json').write_text(json.dumps({'truth_samples':len(truth),'variant':v['pose'],'reference':r['pose']},indent=2))
    def fmt(x):return '—' if x is None else f'{x:.1f}'
    lines.append(f"| {row['profile']} | {row['seed']} | {variant} | {score[variant]} / {score[other]} | {v['grasp']} / {r['grasp']} | {fmt(v['duration'])} / {fmt(r['duration'])} | {fmt(v['p95_cm'])} / {fmt(r['p95_cm'])} | {fmt(v['track_p95'])} / {fmt(r['track_p95'])} | {v['ticks']} / {r['ticks']} |")
lines += ['', 'La durée mesure l’entrée en APPROACH jusqu’à l’entrée en GRASP pour les séquences qui y parviennent : les échecs et cycles censurés ne sont pas inclus. Les prises au premier essai comptent les confirmations du simulateur, pas une preuve de transport stable ; les ticks sont des requêtes de collision, pas des contacts distincts. L’erreur de pose est calculée par interpolation de la trace privilégiée du superviseur au temps des estimations, sans retour vers les contrôleurs. L’écart de vitesse compare la commande à la dérivée de la pose vraie sur 0,2 s, sans compensation de retard : il mêle inertie, retard, glissement et commande, et ne constitue pas un diagnostic isolé. Les capteurs sont des rayons idéaux, sans modèle optique calibré ni incertitude constructeur ; les scores sont partiels, les robots interagissent, et les graines sont peu nombreuses.', '']
failed=[r for r in rows if r['status']!='complete']
if failed:
    lines += ['## Tentatives en échec', '']
    lines += [f"- {r['case']} : code {r['exit']}, score émis {r.get('score')}. Exclu de la table ; l’exclusion peut biaiser l’analyse." for r in failed]
if is_luna:
    lines += ['Le TF-Luna a une distance minimale simulée de 0,2 m ; il sert de garde sur l’approche éloignée puis passe le relais à la vision et à l’odométrie à une distance prédite de 0,23 m. La valeur de 0,23 m est une hypothèse logicielle ; la précision constructeur ±6 cm n’est pas reproduite.', '']
(root/'rapport.md').write_text('\n'.join(lines)+'\n');print('\n'.join(lines))

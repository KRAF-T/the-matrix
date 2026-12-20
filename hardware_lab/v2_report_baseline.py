#!/usr/bin/env python3
"""Summarize completed V2 mirror matches without fabricating missing results."""
import collections
import json
from pathlib import Path
import statistics
import sys
root=Path(sys.argv[1])
manifest=json.loads((root/'manifest.json').read_text())
rows=json.loads((root/'summary.json').read_text()) if (root/'summary.json').exists() else []
complete=[r for r in rows if r['status']=='complete']
lines=['# Baseline V2 : matchs miroir', '',
       f"Commit {manifest['revision']}; {len(complete)}/{len(manifest['seeds'])*len(manifest['profiles'])} matchs terminés. Deux équipes actives exécutent la même stratégie ; les deux couleurs sont présentes, mais il n’y a pas d’échange de stratégies distinctes.", '',
       '| Profil | Graine | Score jaune / bleu | Prises confirmées jaune / bleu | Première panne jaune / bleu | Boucle p50 ms jaune / bleu |',
       '|---|---:|---:|---:|---|---:|']
for row in complete:
    case=root/row['case']; scores=row['result']['score']
    info=[]
    for team in ('yellow','blue'):
        events=[]
        with (case/f'{team}.jsonl').open() as f:
            for line in f:
                try: events.append(json.loads(line))
                except json.JSONDecodeError: continue
        grasp=[e for e in events if e.get('kind')=='grasp_result']
        failure=next((e.get('type','?') for e in events if e.get('kind')=='failure'),'aucune')
        loop=row['result']['teams'][team].get('loop',{}).get('loop_wall_ms',{}).get('p50')
        info.append((f"{sum(bool(e.get('success')) for e in grasp)}/{len(grasp)}",failure,loop))
    def val(x): return '—' if x is None else f'{x:.1f}'
    lines.append(f"| {row['profile']} | {row['seed']} | {scores['yellow']} / {scores['blue']} | {info[0][0]} / {info[1][0]} | {info[0][1]} / {info[1][1]} | {val(info[0][2])} / {val(info[1][2])} |")
lines += ['', '## Tentatives interrompues ou en échec', '']
failed=[r for r in rows if r['status'] != 'complete']
if not failed: lines.append('Aucune tentative en échec enregistrée.')
for row in failed:
    score=row.get('result',{}).get('score')
    lines.append(f"- {row['profile']} graine {row['seed']} : {row['case']}, code {row.get('result',{}).get('returncode')}, score partiel déjà émis {score}. Exclu de la moyenne selon la règle de sortie ; si un score existe, son exclusion peut introduire un biais. Voir supervisor.out.")
lines += ['', '## Scores partiels moyens', '']
for profile in manifest['profiles']:
    group=[r for r in complete if r['profile']==profile]
    if group:
        y=statistics.mean(r['result']['score']['yellow'] for r in group)
        b=statistics.mean(r['result']['score']['blue'] for r in group)
        lines.append(f'- {profile} : {len(group)} matchs, jaune {y:.2f}, bleu {b:.2f}.')
lines += ['', 'L’absence de résultat ou un essai interrompu ne valent pas zéro. Les deux robots interagissent, les trois graines ne suffisent pas à une estimation de fiabilité, et les contacts et la prise de pile sont simplifiés. La confiance estimée n’est pas une erreur de pose ; la trace indépendante de vérité terrain n’est pas encore présente dans cette série.', '']
(root/'rapport.md').write_text('\n'.join(lines)); print('\n'.join(lines))

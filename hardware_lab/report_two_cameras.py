#!/usr/bin/env python3
"""Combine the two separately manifested camera ablation batches."""
import collections
import json
from pathlib import Path
import statistics

base = Path('hardware_lab/results')
roots = [base / 'beacon-two-cameras-stress', base / 'beacon-two-cameras-stress-extra']
lines = ['# Deux caméras de balise sous stress', '',
         'Six matchs : graines 6, 7 et 8 et rôles inversés. Les deux robots disposent du télémètre directionnel et des mêmes caméras ; seule la variante utilise les balises centrale et latérale. La caméra latérale n’est pas utilisée pour localiser le témoin.', '',
         '| Graine | Variante | Score variante / témoin | Prises confirmées variante / témoin | Corrections acceptées / proposées centrale | Corrections acceptées / proposées latérale | Premier échec |',
         '|---:|---|---:|---:|---:|---:|---|']
vscores=[]; rscores=[]
for root in roots:
    for row in json.loads((root / 'summary.json').read_text()):
        if row['exit'] != 0 or not row.get('score'): continue
        team=row['variant_team']; other='blue' if team=='yellow' else 'yellow'
        def events(side):
            return [json.loads(line) for line in (root / row['case'] / f'{side}.jsonl').read_text().splitlines()]
        v, r=events(team),events(other)
        def grasp(ev):
            g=[e for e in ev if e.get('kind')=='grasp_result']
            return f"{sum(bool(e.get('success')) for e in g)}/{len(g)}"
        def fixes(camera):
            f=[e for e in v if e.get('kind')=='beacon' and e.get('camera')==camera]
            return f"{sum(bool(e.get('accepted')) for e in f)}/{len(f)}"
        failure=next((e.get('type','') for e in v if e.get('kind')=='failure'),'aucun')
        vs,rs=row['score'][team],row['score'][other]; vscores.append(vs); rscores.append(rs)
        lines.append(f"| {row['seed']} | {team} | {vs} / {rs} | {grasp(v)} / {grasp(r)} | {fixes('central')} | {fixes('lateral')} | {failure} |")
lines += ['', f'Moyennes des scores partiels : variante {statistics.mean(vscores):.2f}, témoin {statistics.mean(rscores):.2f}.', '',
          'Sur la graine 6 jaune, trois pierres ont été comptées dans tower_back_inner et non dans la zone visée wall_diag_back ; cette prise ne valide pas le placement. Les scores comprennent des points de retour et ne mesurent pas seuls la précision. Les deux équipes interagissent, les six observations ne sont pas indépendantes et la simulation temps réel varie entre exécutions. Les profils physiques et les montages restent provisoires ; aucune conclusion de fiabilité réelle n’est possible.', '',
          'Les données, manifestes, paramètres et journaux se trouvent dans [graine 6](beacon-two-cameras-stress/) et [graines 7 et 8](beacon-two-cameras-stress-extra/).', '']
out=base/'rapport-deux-cameras-stress.md'; out.write_text('\n'.join(lines)); print('\n'.join(lines))

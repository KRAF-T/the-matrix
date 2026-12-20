#!/usr/bin/env python3
"""Summarize beacon-on vs beacon-off stress matches."""
import json
from pathlib import Path
import statistics
import sys
root = Path(sys.argv[1])
manifest = json.loads((root / 'manifest.json').read_text())
rows = json.loads((root / 'summary.json').read_text()) if (root / 'summary.json').exists() else []
lines = ['# Localisation par caméra centrale en stress', '',
         'Les deux robots utilisent le télémètre directionnel et la même caméra ; seule la variante exploite la balise. ',
         f"Graines {manifest['seeds']} ; matchs terminés : {sum(r['exit'] == 0 and bool(r['score']) for r in rows)}/{2*len(manifest['seeds'])*len(manifest['profiles'])}.", '',
         '| Graine | Couleur | Score variante | Score témoin | Corrections acceptées / proposées | Prises variante / témoin | Premier échec variante |',
         '|---:|---|---:|---:|---:|---:|---|']
for row in rows:
    if row['exit'] != 0 or not row.get('score'): continue
    team = row['variant_team']; other = 'blue' if team == 'yellow' else 'yellow'
    def events(side):
        return [json.loads(line) for line in (root / row['case'] / f'{side}.jsonl').read_text().splitlines()]
    v, ref = events(team), events(other)
    fixes = [x for x in v if x.get('kind') == 'beacon']
    def grasps(ev):
        g = [x for x in ev if x.get('kind') == 'grasp_result']
        return f"{sum(bool(x.get('success')) for x in g)}/{len(g)}"
    failure = next((x.get('type', '') for x in v if x.get('kind') == 'failure'), 'aucun')
    lines.append(f"| {row['seed']} | {team} | {row['score'][team]} | {row['score'][other]} | {sum(bool(x.get('accepted')) for x in fixes)}/{len(fixes)} | {grasps(v)} / {grasps(ref)} | {failure} |")
lines += ['', 'La correction proposée est issue de la balise et reste soumise au filtre de cohérence de l’estimateur. Les scores sont partiels, les robots interagissent, et les graines sont peu nombreuses. Les essais interrompus ne sont pas comptés comme des scores nuls. La caméra est simulée et sa calibration physique reste à valider.', '']
(root / 'rapport.md').write_text('\n'.join(lines))
print('\n'.join(lines))

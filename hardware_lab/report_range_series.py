#!/usr/bin/env python3
"""Summarize completed paired range experiments, including actual handoffs."""
import json
from pathlib import Path
import statistics
import sys

root = Path(sys.argv[1])
manifest = json.loads((root / 'manifest.json').read_text())
rows = json.loads((root / 'summary.json').read_text()) if (root / 'summary.json').exists() else []
lines = ['# Télémètre en match contre stratégie pile sans télémètre', '',
         f"Variante : {manifest['variant']}. Graines : {manifest['seeds']}. "
         f"Profils : {manifest['profiles']}. Matchs terminés : {sum(r['exit'] == 0 and bool(r['score']) for r in rows)}/{len(manifest['seeds'])*len(manifest['profiles'])*2}.", '',
         '| Profil | Couleur variante | Graine | Score variante | Score témoin | Mesures utilisées | Prises confirmées variante/témoin | Première panne variante |',
         '|---|---|---:|---:|---:|---:|---:|---|']
completed = []
for row in rows:
    if row['exit'] != 0 or not row.get('score'):
        continue
    team = row['variant_team']; other = 'blue' if team == 'yellow' else 'yellow'
    def events(side):
        path = root / row['case'] / f'{side}.jsonl'
        return [json.loads(line) for line in path.read_text().splitlines()]
    v, ref = events(team), events(other)
    def grasp(es):
        records = [e for e in es if e.get('kind') == 'grasp_result']
        return f"{sum(bool(e.get('success')) for e in records)}/{len(records)}"
    failure = next((e.get('type', e.get('detail', '')) for e in v if e.get('kind') == 'failure'), 'aucune')
    controls = sum(e.get('kind') == 'range_control' for e in v)
    vs, rs = row['score'][team], row['score'][other]
    lines.append(f"| {row['profile']} | {team} | {row['seed']} | {vs} | {rs} | {controls} ticks | {grasp(v)} / {grasp(ref)} | {failure} |")
    completed.append((row['profile'], vs, rs))
lines += ['', '## Moyennes descriptives', '']
for profile in manifest['profiles']:
    group = [(v, r) for p, v, r in completed if p == profile]
    if group:
        lines.append(f"- {profile} : {len(group)} matchs, score partiel moyen {statistics.mean(v for v,r in group):.2f} avec variante, {statistics.mean(r for v,r in group):.2f} pour le témoin.")
lines += ['', "Le score est partiel. Les adversaires interagissent ; les rôles inversés ne sont pas des échantillons indépendants. Les ticks de contrôle ne sont pas des mesures indépendantes. Les confirmations de prise utilisent le retour idéalisé du simulateur. La géométrie et les profils mécaniques ne constituent pas une calibration réelle. Les matchs manquants ou en échec ne sont pas comptés comme des scores nuls.", '']
(root / 'rapport.md').write_text('\n'.join(lines))
print('\n'.join(lines))

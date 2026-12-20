#!/usr/bin/env python3
"""Summarize partial dual match series without treating missing runs as zero."""
import argparse
import json
from pathlib import Path
import statistics


def moments(path):
    if not path.exists():
        return {'log_status': 'missing'}
    events = []
    with path.open() as stream:
        for line in stream:
            try:
                events.append(json.loads(line))
            except json.JSONDecodeError as exc:
                raise ValueError(f'corrupt controller log: {path}') from exc
    grasps = [e for e in events if e.get('kind') == 'grasp_result']
    releases = [e for e in events if e.get('kind') == 'release']
    failures = [e for e in events if e.get('kind') == 'failure']
    return {'log_status': 'present', 'grasp_attempts': len(grasps),
            'grasp_successes': sum(bool(e.get('success')) for e in grasps),
            'first_grasp_s': next((e.get('t') for e in grasps if e.get('success')), None),
            'first_release_s': releases[0].get('t') if releases else None,
            'failure_events': len(failures), 'first_failure': failures[0] if failures else None}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory', type=Path)
    p.add_argument('--out', type=Path)
    a = p.parse_args()
    root = a.directory
    manifest = json.loads((root / 'manifest.json').read_text())
    raw = json.loads((root / 'summary.json').read_text()) if (root / 'summary.json').exists() else []
    rows = []
    for r in raw:
        score = r.get('score')
        if r.get('exit') != 0 or not isinstance(score, dict):
            rows.append({'profile': r['profile'], 'seed': r['seed'], 'variant_team': r['variant_team'],
                         'status': 'failed', 'exit': r.get('exit')})
            continue
        variant = r['variant_team']
        reference = 'blue' if variant == 'yellow' else 'yellow'
        case = root / r.get('case', f"{r['profile']}_s{r['seed']}_{variant}")
        ticks = score.get('collision_ticks') or {}
        rows.append({'profile': r['profile'], 'seed': r['seed'], 'variant_team': variant,
                     'status': 'completed', 'variant_score': score[variant], 'reference_score': score[reference],
                     'variant_detail': score.get('detail', {}).get(variant),
                     'reference_detail': score.get('detail', {}).get(reference),
                     'variant_collision_ticks': ticks.get(variant), 'reference_collision_ticks': ticks.get(reference),
                     'variant_controller': moments(case / (variant + '.jsonl')),
                     'reference_controller': moments(case / (reference + '.jsonl'))})
    groups = []
    for profile in manifest['profiles']:
        for team in manifest['assignments']:
            v = [r for r in rows if r['status'] == 'completed' and r['profile'] == profile and r['variant_team'] == team]
            groups.append({'profile': profile, 'variant_team': team, 'completed': len(v),
                           'requested': len(manifest['seeds']),
                           'variant_mean_partial_score': statistics.mean(r['variant_score'] for r in v) if v else None,
                           'reference_mean_partial_score': statistics.mean(r['reference_score'] for r in v) if v else None})
    result = {'expected_matches': len(manifest['profiles']) * len(manifest['assignments']) * len(manifest['seeds']),
              'completed_matches': sum(r['status'] == 'completed' for r in rows), 'groups': groups, 'matches': rows,
              'limits': 'Partial score only; collision ticks cover motion queries, not all physical contacts. '
                        'Both robots interact, so role-swapped matches are paired conditions, not independent samples.'}
    target = a.out or root / 'analysis.json'
    target.write_text(json.dumps(result, indent=2))
    print(json.dumps({k: result[k] for k in ('expected_matches', 'completed_matches', 'groups')}, indent=2))


if __name__ == '__main__':
    main()

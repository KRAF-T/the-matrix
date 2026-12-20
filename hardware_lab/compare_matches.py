#!/usr/bin/env python3
"""Summarize paired results; missing or failed runs are never scored as zero."""
import argparse
import json
from pathlib import Path
import statistics


def load_row(folder, seed):
    summary_path = folder / 'summary.json'
    if not summary_path.exists():
        return {'seed': seed, 'status': 'missing_summary'}
    records = json.loads(summary_path.read_text())
    row = next((r for r in records if r['seed'] == seed), None)
    if row is None:
        return {'seed': seed, 'status': 'missing_run'}
    if row.get('exit') != 0 or not isinstance(row.get('score'), dict):
        return {'seed': seed, 'status': 'failed', 'exit': row.get('exit')}
    events = []
    path = folder / ('seed_' + str(seed)) / 'controller.jsonl'
    if path.exists():
        with path.open() as source:
            for line in source:
                try:
                    events.append(json.loads(line))
                except json.JSONDecodeError:
                    raise ValueError(f'invalid controller log: {path}')
    transitions = [e for e in events if e.get('kind') == 'transition']
    grasps = [e for e in events if e.get('kind') == 'grasp_result']
    release = [e for e in events if e.get('kind') == 'release']
    truth_path = folder / ('seed_' + str(seed)) / 'evaluation' / 'ground_truth.jsonl'
    collision_ticks = None
    if truth_path.exists():
        with truth_path.open() as truth_file:
            for truth_line in truth_file:
                collision_ticks = json.loads(truth_line).get('collision_ticks')
    first_grasp = next((e.get('t') for e in grasps if e.get('success')), None)
    first_drop = release[0].get('t') if release else None
    approach = next((e.get('t') for e in transitions if e.get('state') == 'APPROACH'), None)
    return {'seed': seed, 'status': 'completed', 'score_partial': row['score'].get('total'),
            'stones': row['score'].get('stones_in_zones'), 'walls': row['score'].get('walls'),
            'arrival': row['score'].get('arrival'), 'classification': row.get('classification'),
            'grasp_attempts': len(grasps), 'grasp_successes': sum(bool(e.get('success')) for e in grasps),
            'collision_ticks': collision_ticks, 'first_approach_s': approach, 'first_grasp_s': first_grasp, 'first_release_s': first_drop,
            'first_grasp_to_release_s': (first_drop - first_grasp) if first_drop is not None and first_grasp is not None else None}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--reference', type=Path, required=True)
    p.add_argument('--variant', type=Path, required=True)
    p.add_argument('--seeds', type=int, nargs='+', required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    results = {name: [load_row(path, seed) for seed in a.seeds]
               for name, path in [('reference', a.reference), ('variant', a.variant)]}
    for name in ("reference", "variant"):
        completed = [r for r in results[name] if r['status'] == 'completed' and r['score_partial'] is not None]
        results[name + '_stats'] = {'completed': len(completed), 'requested': len(a.seeds),
                                    'mean_partial_score': statistics.mean(r['score_partial'] for r in completed) if completed else None}
    results['limits'] = ('Idle opponent, yellow only; three seeds are exploratory. Partial score excludes '
                         'unimplemented actions. Gripper selection is not physical validation; collision_ticks, when present, '
                         'count motion-query collision ticks only, not distinct contacts; dropped-object counters are unavailable.')
    a.out.write_text(json.dumps(results, indent=2))
    print(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()

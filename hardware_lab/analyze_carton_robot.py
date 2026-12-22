#!/usr/bin/env python3
"""Validate robot trial records and flag timestep sensitivity, not physical accuracy."""
import argparse
import json
from pathlib import Path

MODES = ('stationary', 'translation', 'rotation', 'combined', 'braking')
FRICTIONS = (.2, .6)
RATES = (120, 240, 480, 960)


def read_run(path, hz):
    results = {}
    samples = {}
    for line in path.read_text().splitlines():
        item = json.loads(line)
        key = (item['mu'], item['mode'])
        if item['hz'] != hz or key[0] not in FRICTIONS or key[1] not in MODES:
            raise ValueError(f'{path}: unexpected trial identity')
        if item['kind'] == 'sample':
            samples.setdefault(key, []).append(item)
        elif item['kind'] == 'result':
            if key in results:
                raise ValueError(f'{path}: duplicate result')
            results[key] = item
        else:
            raise ValueError(f'{path}: unknown record')
    expected = {(mu, mode) for mu in FRICTIONS for mode in MODES}
    if set(results) != expected or set(samples) != expected:
        raise ValueError(f'{path}: missing trial')
    for key, row in results.items():
        frames = samples[key]
        if len(frames) != 91 or abs(frames[0]['t_s']) > 1e-8 or abs(frames[-1]['t_s'] - 3) > 1e-7:
            raise ValueError(f'{path}: incomplete samples for {key}')
        if not all(row[k] for k in ('grasped', 'lifted', 'held_final', 'upper_free_always')):
            raise ValueError(f'{path}: grasp/lift/free-body check failed for {key}')
        if key[1] in ('translation', 'combined', 'braking') and row['robot_distance_m'] < .35:
            raise ValueError(f'{path}: translation failed for {key}')
        if key[1] in ('rotation', 'combined') and row['max_yaw_rad'] < 1:
            raise ValueError(f'{path}: rotation failed for {key}')
        if key[1] == 'stationary' and (row['max_shear_m'] > .001 or row['robot_distance_m'] > .001):
            raise ValueError(f'{path}: stationary control failed for {key}')
    return results, samples


def analyze(directory):
    runs = {hz: read_run(directory / f'{hz}.jsonl', hz)[0] for hz in RATES}
    repeat, _ = read_run(directory / '240-repeat.jsonl', 240)
    rows = []
    for key in runs[240]:
        shear = {str(hz): runs[hz][key]['max_shear_m'] for hz in RATES}
        a, b = shear['480'], shear['960']
        # Diagnostic tolerance, not a physical validation criterion.
        converged = abs(a - b) <= max(.001, .2 * max(a, b))
        rows.append({'mu': key[0], 'mode': key[1], 'shear_m_by_hz': shear,
                     'repeat_240_difference_m': abs(shear['240'] - repeat[key]['max_shear_m']),
                     'timestep_check_480_vs_960': 'pass' if converged else 'fail'})
    return {'diagnostic': '480 vs 960 Hz: absolute difference <= max(1 mm, 20% of larger value); exploratory, not physical validation', 'cases': rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    result = analyze(args.directory)
    (args.directory / 'quality.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))

if __name__ == '__main__':
    main()

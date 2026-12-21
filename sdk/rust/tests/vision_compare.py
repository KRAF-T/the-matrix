"""Compare the Rust vision output with the Python reference, image by image.

    python3 sdk/rust/tests/vision_compare.py python.json rust.json

Detections are matched by marker ID and nearest corners. Prints the largest differences and exits 1
if a detection, a face, a level or an acceptance decision differs, or if a pose differs by more
than the tolerances below.
"""
import json
import math
import sys

CORNER_PX = 1e-3       # same detector: corners must agree to the thousandth of a pixel
POSITION_M = 1e-6
ERR_PX = 1e-6


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def flat(m):
    return [x for row in m for x in row]


def main(python_path, rust_path):
    py = {row['image']: row for row in json.load(open(python_path))}
    rs = {row['image']: row for row in json.load(open(rust_path))}
    problems = []
    worst = {'corner_px': 0.0, 't_m': 0.0, 'R': 0.0, 'err_px': 0.0, 'stone_center_m': 0.0, 'stone_yaw_rad': 0.0}
    counts = {'images': 0, 'detections': 0, 'stones': 0, 'ambiguous': 0, 'obstructed_flags': 0}
    if set(py) != set(rs):
        problems.append(f'image sets differ: {sorted(set(py) ^ set(rs))}')
    for name in sorted(set(py) & set(rs)):
        a, b = py[name], rs[name]
        counts['images'] += 1
        if a['obstructed'] != b['obstructed']:
            problems.append(f'{name}: obstructed {a["obstructed"]} vs {b["obstructed"]}')
        counts['obstructed_flags'] += a['obstructed']
        if len(a['detections']) != len(b['detections']):
            problems.append(f'{name}: {len(a["detections"])} detections in Python, {len(b["detections"])} in Rust')
        unmatched = list(b['detections'])
        for d in a['detections']:
            same_id = [e for e in unmatched if e['id'] == d['id']]
            if not same_id:
                problems.append(f'{name}: marker {d["id"]} missing in Rust')
                continue
            e = min(same_id, key=lambda e: dist(flat(d['corners']), flat(e['corners'])))
            unmatched.remove(e)
            counts['detections'] += 1
            worst['corner_px'] = max(worst['corner_px'], dist(flat(d['corners']), flat(e['corners'])))
            if len(d['candidates']) != len(e['candidates']):
                problems.append(f'{name}: marker {d["id"]} has {len(d["candidates"])} vs {len(e["candidates"])} candidates')
            for c, k in zip(d['candidates'], e['candidates']):
                worst['t_m'] = max(worst['t_m'], dist(c['t'], k['t']))
                worst['R'] = max(worst['R'], dist(flat(c['R']), flat(k['R'])))
                if c['err'] is not None and k['err'] is not None:
                    worst['err_px'] = max(worst['err_px'], abs(c['err'] - k['err']))
            if d['id'] == 13:
                s, r = d.get('stone'), e.get('stone')
                if (s is None) != (r is None):
                    problems.append(f'{name}: stone accepted in {"Python" if s else "Rust"} only')
                elif s:
                    counts['stones'] += 1
                    counts['ambiguous'] += s['face'] == 'ambiguous'
                    if (s['face'], s['level']) != (r['face'], r['level']):
                        problems.append(f'{name}: stone face/level {s["face"]}/{s["level"]} vs {r["face"]}/{r["level"]}')
                    worst['stone_center_m'] = max(worst['stone_center_m'], dist(s['center'], r['center']))
                    if s['yaw'] is not None and r['yaw'] is not None:
                        delta = math.atan2(math.sin(2 * (s['yaw'] - r['yaw'])), math.cos(2 * (s['yaw'] - r['yaw']))) / 2
                        worst['stone_yaw_rad'] = max(worst['stone_yaw_rad'], abs(delta))
            if d['id'] == 6 and (d.get('beacon') is None) != (e.get('beacon') is None):
                problems.append(f'{name}: beacon accepted in one implementation only')
        for e in unmatched:
            problems.append(f'{name}: extra marker {e["id"]} in Rust')
    if worst['corner_px'] > CORNER_PX or worst['t_m'] > POSITION_M or worst['err_px'] > ERR_PX or worst['stone_center_m'] > POSITION_M:
        problems.append(f'differences above tolerance: {worst}')
    print(json.dumps({'counts': counts, 'worst': worst}, indent=1))
    for p in problems:
        print('MISMATCH', p)
    print('OK: Rust matches Python' if not problems else f'{len(problems)} mismatches')
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:3]))

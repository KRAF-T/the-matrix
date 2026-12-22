"""Aggregate campaign results: scores, dispersion, reproducibility, throughput and cost.

    python -m batch.analyze report runs/smoke
    python -m batch.analyze compare runs/w1 runs/w2 runs/w4 runs/w8 --md docs/benchmark.md
    python -m batch.analyze csv runs/smoke > smoke.csv
"""
from __future__ import annotations

import argparse
import csv
import gzip
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path


def load(out_dir: Path):
    rows = {}
    path = Path(out_dir) / 'results.jsonl'
    if path.exists():
        for line in path.read_text(encoding='utf-8').splitlines():
            if line.strip():
                row = json.loads(line)
                rows[row['id']] = row           # a re-run replaces the earlier line
    for p in (Path(out_dir) / 'matches').glob('*/result.json'):      # results.jsonl may be missing after a crash
        row = json.loads(p.read_text(encoding='utf-8'))
        rows.setdefault(row['id'], row)
    manifest = {}
    if (Path(out_dir) / 'campaign.json').exists():
        manifest = json.loads((Path(out_dir) / 'campaign.json').read_text(encoding='utf-8'))
    return list(rows.values()), manifest


# -- small statistics (no numpy needed) ------------------------------------------------------------------------
def mean(xs):
    return sum(xs) / len(xs) if xs else float('nan')


def sd(xs):
    return statistics.stdev(xs) if len(xs) > 1 else 0.0


def pct(xs, q):
    if not xs:
        return float('nan')
    xs = sorted(xs)
    k = (len(xs) - 1) * q
    lo, hi = math.floor(k), math.ceil(k)
    return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


def mann_whitney_p(a, b):
    """Two-sided Mann-Whitney U p-value (normal approximation with tie correction)."""
    n1, n2 = len(a), len(b)
    if n1 < 2 or n2 < 2:
        return None
    combined = sorted([(v, 0) for v in a] + [(v, 1) for v in b])
    ranks = [0.0] * len(combined)
    i, tie_term = 0, 0.0
    while i < len(combined):
        j = i
        while j + 1 < len(combined) and combined[j + 1][0] == combined[i][0]:
            j += 1
        for k in range(i, j + 1):
            ranks[k] = (i + j) / 2 + 1
        t = j - i + 1
        tie_term += t ** 3 - t
        i = j + 1
    r1 = sum(r for r, (_, g) in zip(ranks, combined) if g == 0)
    u1 = r1 - n1 * (n1 + 1) / 2
    n = n1 + n2
    sigma2 = n1 * n2 / 12 * ((n + 1) - tie_term / (n * (n - 1)))
    if sigma2 <= 0:
        return 1.0
    z = (abs(u1 - n1 * n2 / 2) - 0.5) / math.sqrt(sigma2)
    return math.erfc(max(z, 0) / math.sqrt(2))


def fmt(x, digits=2):
    if x is None or (isinstance(x, float) and math.isnan(x)):
        return '–'
    return f'{x:.{digits}f}' if isinstance(x, float) else str(x)


# -- traces ----------------------------------------------------------------------------------------------------
def _trace_rows(match_dir: Path):
    path = match_dir / 'physics_trace.jsonl.gz'
    if not path.exists():
        return None
    with gzip.open(path, 'rt', encoding='utf-8') as f:
        return [json.loads(line) for line in f if line.startswith('[')]


def compare_traces(dir_a: Path, dir_b: Path):
    """Compare two physics traces. Row layout: [tick, t, yx, yz, yyaw, bx, bz, byaw, stones_rounded, stones_exact, collisions]."""
    a, b = _trace_rows(dir_a), _trace_rows(dir_b)
    if a is None or b is None:
        return None
    out = {'identical': a == b, 'rows': (len(a), len(b)), 'first_divergence_s': None,
           'max_dev_yellow_m': 0.0, 'max_dev_blue_m': 0.0, 'max_dev_pami_m': 0.0, 'stones_differ_rows': 0, 'stones_exact_differ_rows': 0, 'collisions_equal': a[-1][10] == b[-1][10]}
    for ra, rb in zip(a, b):
        if ra != rb and out['first_divergence_s'] is None:
            out['first_divergence_s'] = ra[1]
        out['max_dev_yellow_m'] = max(out['max_dev_yellow_m'], math.hypot(ra[2] - rb[2], ra[3] - rb[3]))
        out['max_dev_blue_m'] = max(out['max_dev_blue_m'], math.hypot(ra[5] - rb[5], ra[6] - rb[6]))
        for pa, pb in zip(ra[11] if len(ra) > 11 else [], rb[11] if len(rb) > 11 else []):
            out['max_dev_pami_m'] = max(out['max_dev_pami_m'], math.hypot(pa[0] - pb[0], pa[1] - pb[1]))
        out['stones_differ_rows'] += ra[8] != rb[8]
        out['stones_exact_differ_rows'] += ra[9] != rb[9]
    if len(a) != len(b) and out['first_divergence_s'] is None:
        out['first_divergence_s'] = (a if len(a) < len(b) else b)[-1][1]
    return out


# -- sections --------------------------------------------------------------------------------------------------
def group(rows, keys):
    g = defaultdict(list)
    for r in rows:
        g[tuple(r.get(k) for k in keys)].append(r)
    return dict(sorted(g.items(), key=lambda kv: tuple(str(x) for x in kv[0])))


def results_table(rows):
    lines = ['| scenario | strategy | profile | n ok / n | yellow mean ± sd [min–max] | blue mean ± sd | wall s (mean ± sd) | sim/wall | CPU-s / match | peak RSS MB |',
             '|---|---|---|---|---|---|---|---|---|---|']
    for (sc, st, pr), rs in group(rows, ('scenario', 'strategy', 'profile')).items():
        ok = [r for r in rs if r['status'] == 'ok']
        y = [r['score_yellow'] for r in ok if r.get('score_yellow') is not None]
        b = [r['score_blue'] for r in ok if r.get('score_blue') is not None]
        wall = [r['wall_s'] for r in ok]
        rtf = [r['realtime_factor'] for r in ok if r.get('realtime_factor')]
        cpu = [r['resources'].get('cpu_s') for r in ok if r.get('resources', {}).get('cpu_s') is not None]
        rss = [r['resources'].get('peak_rss_mb') for r in ok if r.get('resources', {}).get('peak_rss_mb') is not None]
        lines.append(f'| {sc} | {st} | {pr} | {len(ok)}/{len(rs)} | {fmt(mean(y), 1)} ± {fmt(sd(y), 1)} [{fmt(min(y) if y else None, 0)}–{fmt(max(y) if y else None, 0)}] '
                     f'| {fmt(mean(b), 1)} ± {fmt(sd(b), 1)} | {fmt(mean(wall), 1)} ± {fmt(sd(wall), 1)} | {fmt(mean(rtf))} '
                     f'| {fmt(mean(cpu), 1)} | {fmt(max(rss) if rss else None, 0)} |')
    return '\n'.join(lines)


def reproducibility(rows, out_dir: Path):
    """Same (scenario, strategy, profile, seed), several repeats: how many distinct outcomes?"""
    lines = ['| scenario | strategy | profile | seed | repeats | distinct scores | distinct traces | distinct decision chronologies | first divergence (sim s) | max position deviation yellow / blue / PAMI (mm) |',
             '|---|---|---|---|---|---|---|---|---|---|']
    any_row = False
    for key, rs in group([r for r in rows if r['status'] == 'ok'], ('scenario', 'strategy', 'profile', 'seed')).items():
        if len(rs) < 2:
            continue
        any_row = True
        scores = {(r.get('score_yellow'), r.get('score_blue')) for r in rs}
        traces = {r.get('trace_sha256') for r in rs}
        decisions = {json.dumps(r.get('decisions', {}), sort_keys=True) for r in rs}
        rs = sorted(rs, key=lambda r: r['repeat'])
        div, dev_y, dev_b, dev_p = [], [], [], []
        for other in rs[1:]:
            c = compare_traces(Path(out_dir) / 'matches' / rs[0]['id'], Path(out_dir) / 'matches' / other['id'])
            if c is None:
                continue
            if c['first_divergence_s'] is not None:
                div.append(c['first_divergence_s'])
            dev_y.append(c['max_dev_yellow_m'] * 1000)
            dev_b.append(c['max_dev_blue_m'] * 1000)
            dev_p.append(c['max_dev_pami_m'] * 1000)
        lines.append(f'| {key[0]} | {key[1]} | {key[2]} | {key[3]} | {len(rs)} | {len(scores)} | {len(traces)} | {len(decisions)} '
                     f'| {fmt(min(div) if div else None, 2) if div else "none (identical)"} '
                     f'| {fmt(max(dev_y) if dev_y else None, 3)} / {fmt(max(dev_b) if dev_b else None, 3)} / {fmt(max(dev_p) if dev_p else None, 3)} |')
    return '\n'.join(lines) if any_row else '_no seed was repeated in this campaign_'


def cost_summary(rows, manifest):
    ok = [r for r in rows if r['status'] == 'ok']
    summary = manifest.get('summary', {})
    wall = summary.get('wall_s')
    cpu_total = sum(r['resources'].get('cpu_s', 0) for r in ok if r.get('resources'))
    out = {'workers': manifest.get('workers'), 'matches_ok': len(ok), 'matches_total': len(rows),
           'campaign_wall_s': wall, 'cpu_s_total': round(cpu_total, 1)}
    if wall:
        out['matches_per_hour'] = round(len(ok) / wall * 3600, 2)
    if cpu_total:
        out['matches_per_cpu_hour'] = round(len(ok) / cpu_total * 3600, 2)
    if ok:
        out['mean_wall_s'] = round(mean([r['wall_s'] for r in ok]), 1)
        out['mean_cores_per_match'] = round(mean([r['resources'].get('cores_mean') or 0 for r in ok]), 2)
        out['peak_rss_mb_max'] = max(r['resources'].get('peak_rss_mb', 0) for r in ok)
        out['mean_load1'] = round(mean([r.get('load_start', 0) for r in ok]), 1)
        forced = [r['virtual_clock']['forced_steps'] for r in ok if r.get('virtual_clock')]
        if forced:
            out['forced_steps_total'] = sum(forced)
    return out


def report(out_dir):
    rows, manifest = load(Path(out_dir))
    parts = [f'# Campaign {Path(out_dir)}', '']
    env = manifest.get('environment')
    if env:
        parts += [f"Godot {env.get('godot')}, Python {env.get('python')}, {env.get('platform')} ({env.get('cpus')} CPUs), "
                  f"commit {str(env.get('git_commit'))[:10]}{' (modified tree)' if env.get('git_dirty') else ''}", '']
    parts += ['## Results', results_table(rows), '', '## Reproducibility', reproducibility(rows, Path(out_dir)), '',
              '## Cost', '```json', json.dumps(cost_summary(rows, manifest), indent=1), '```']
    bad = [r for r in rows if r['status'] != 'ok']
    if bad:
        parts += ['', '## Matches that did not end ok'] + [f"- {r['id']}: {r['status']} {r.get('error') or ''}" for r in bad]
    return '\n'.join(parts)


def compare(out_dirs, md_path=None):
    """Scaling and parity between campaigns that ran the same tasks with different worker counts / profiles."""
    campaigns = []
    for d in out_dirs:
        rows, manifest = load(Path(d))
        campaigns.append({'dir': str(d), 'rows': rows, 'manifest': manifest, 'cost': cost_summary(rows, manifest)})
    base = campaigns[0]
    lines = ['## Throughput and cost', '',
             '| campaign | workers | matches ok | wall (s) | matches / hour | speed-up vs first | efficiency | CPU-s / match | matches / CPU-hour | mean cores / match | mean wall / match (s) | host load at start | forced steps |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for c in campaigns:
        k = c['cost']
        ok = k['matches_ok']
        speed = (k.get('matches_per_hour') or 0) / (base['cost'].get('matches_per_hour') or float('nan'))
        eff = speed * (base['cost']['workers'] or 1) / (k['workers'] or 1)
        lines.append(f"| {Path(c['dir']).name} | {k['workers']} | {ok}/{k['matches_total']} | {fmt(k['campaign_wall_s'], 0)} | {fmt(k.get('matches_per_hour'))} "
                     f"| {fmt(speed)} | {fmt(eff)} | {fmt(k['cpu_s_total'] / ok if ok else None, 1)} | {fmt(k.get('matches_per_cpu_hour'))} "
                     f"| {fmt(k.get('mean_cores_per_match'))} | {fmt(k.get('mean_wall_s'), 1)} | {fmt(k.get('mean_load1'), 1)} | {k.get('forced_steps_total', '–')} |")
    lines += ['', '## Parity of outcomes with the first campaign (same tasks)', '',
              '| campaign | scenario | strategy | profile | n | Δ mean score yellow | Δ mean score blue | Mann-Whitney p (yellow+blue) | identical physics trace for same seed | identical decision chronology |',
              '|---|---|---|---|---|---|---|---|---|---|']
    base_by_group = group([r for r in base['rows'] if r['status'] == 'ok'], ('scenario', 'strategy', 'profile'))
    for c in campaigns[1:]:
        for key, rs in group([r for r in c['rows'] if r['status'] == 'ok'], ('scenario', 'strategy', 'profile')).items():
            ref = base_by_group.get(key)
            if not ref:
                continue
            ys, yr = [r['score_yellow'] for r in rs], [r['score_yellow'] for r in ref]
            bs, br = [r['score_blue'] for r in rs], [r['score_blue'] for r in ref]
            p = mann_whitney_p([a + b for a, b in zip(ys, bs)], [a + b for a, b in zip(yr, br)])
            ref_by_id = {r['id']: r for r in ref}
            same_trace = [r.get('trace_sha256') == ref_by_id[r['id']].get('trace_sha256') for r in rs if r['id'] in ref_by_id]
            same_dec = [r.get('decisions') == ref_by_id[r['id']].get('decisions') for r in rs if r['id'] in ref_by_id]
            lines.append(f"| {Path(c['dir']).name} | {key[0]} | {key[1]} | {key[2]} | {len(rs)} vs {len(ref)} | {fmt(mean(ys) - mean(yr), 2)} | {fmt(mean(bs) - mean(br), 2)} "
                         f"| {fmt(p, 3) if p is not None else '–'} | {sum(same_trace)}/{len(same_trace)} | {sum(same_dec)}/{len(same_dec)} |")
    text = '\n'.join(lines)
    if md_path:
        Path(md_path).write_text(text + '\n', encoding='utf-8')
    return text


def to_csv(out_dir, stream):
    rows, _ = load(Path(out_dir))
    columns = ['id', 'scenario', 'strategy', 'profile', 'seed', 'repeat', 'status', 'score_yellow', 'score_blue', 'sim_s',
               'wall_s', 'realtime_factor', 'trace_sha256', 'load_start', 'load_end']
    resource_columns = ['cpu_s', 'cores_mean', 'peak_rss_mb', 'gpu_util_mean_pct']
    writer = csv.writer(stream)
    writer.writerow(columns + resource_columns)
    for r in rows:
        writer.writerow([r.get(c) for c in columns] + [r.get('resources', {}).get(c) for c in resource_columns])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('report').add_argument('out', type=Path)
    c = sub.add_parser('compare')
    c.add_argument('dirs', nargs='+', type=Path)
    c.add_argument('--md', type=Path)
    sub.add_parser('csv').add_argument('out', type=Path)
    args = parser.parse_args(argv)
    if args.command == 'report':
        print(report(args.out))
    elif args.command == 'compare':
        print(compare(args.dirs, args.md))
    else:
        to_csv(args.out, sys.stdout)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

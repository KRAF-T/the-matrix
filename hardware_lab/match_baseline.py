#!/usr/bin/env python3
"""Run independent full-match reference seeds against the existing idle opponent.

This is not equivalent to the earlier dual-controller series. The output folder
must not exist; failures are preserved and do not become zero scores.
"""
import argparse
import hashlib
import json
import signal
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', required=True)
    p.add_argument('--seeds', type=int, nargs='+', required=True)
    p.add_argument('--config', default='autonomy/configs/full_match.json')
    args = p.parse_args()
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=False)
    revision = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    diff = subprocess.check_output(['git', 'diff', '--binary'], cwd=ROOT)
    (out / 'tracked.patch').write_bytes(diff)
    hashes = {}
    for name in ['arena.gd', 'gripper.gd', 'autonomy/configs/full_match.json', 'examples/configs/nominal.json', args.config]:
        hashes[name] = hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
    manifest = {'revision': revision, 'tracked_patch_sha256': hashlib.sha256(diff).hexdigest(),
                'source_sha256': hashes, 'seeds': args.seeds, 'opponent': 'dual-idle',
                'team': 'yellow', 'strategy': args.config,
                'note': 'Scores partial; untracked files are not included in tracked.patch.'}
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2))
    rows = []
    for seed in args.seeds:
        run = out / ('seed_' + str(seed))
        cmd = [sys.executable, '-m', 'autonomy.run', '--config', args.config,
               '--out', str(run), '--seed', str(seed), '--launch-godot', '--no-record',
               '--godot-arg=--dual-idle', '--engine-arg=--log-file',
               '--engine-arg=' + str(out / ('engine_%s.log' % seed))]
        print('START', seed, flush=True)
        with (out / ('seed_%s.stdout' % seed)).open('w') as log:
            proc = subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
            try:
                code = proc.wait(timeout=360)
            except (subprocess.TimeoutExpired, KeyboardInterrupt) as exc:
                # Give autonomy.run a chance to execute its Godot cleanup before
                # resorting to killing the controller process.
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
                if isinstance(exc, KeyboardInterrupt):
                    raise
                code = 'timeout'
        row = {'seed': seed, 'exit': code}
        metrics = run / 'metrics.json'
        run_summary = run / 'summary.json'
        status = json.loads(run_summary.read_text()).get('runner_status') if run_summary.exists() else None
        row['runner_status'] = status
        if code == 0 and status == 'completed' and metrics.exists():
            value = json.loads(metrics.read_text())
            row.update({'classification': value.get('classification'), 'score': value.get('score'),
                        'arrival': value.get('arrival'), 'first_failure': value.get('first_failure')})
        rows.append(row)
        (out / 'summary.json').write_text(json.dumps(rows, indent=2))
        print('DONE', seed, json.dumps(row), flush=True)
    return 0 if all(row['exit'] == 0 and row['runner_status'] == 'completed' for row in rows) else 1


if __name__ == '__main__':
    sys.exit(main())

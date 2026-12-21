"""Campaign runner: many isolated matches, N at a time.

    python -m batch.campaign run campaigns/smoke.json --out runs/smoke --workers 4
    python -m batch.campaign run campaigns/smoke.json --out runs/smoke --workers 4 --resume    # after an interruption
    python -m batch.campaign list campaigns/smoke.json                                         # tasks, no execution
    python -m batch.campaign report runs/smoke                                                  # tables from results

Each match gets its own directory under ``<out>/matches/<id>`` (configs, logs, resource samples, compressed physics
trace, result.json), its own block of ports, its own tokens and nonce (the supervisor draws them per launch), and its own
process groups, killed as a tree at the end. ``<out>/results.jsonl`` accumulates one line per finished match; an
interrupted campaign is resumed by re-running the same command with ``--resume``: finished matches are kept, unfinished
ones are redone (their partial directory is moved to ``<out>/partial``).
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from . import runner, spec


def load_results(out_dir):
    results = {}
    for path in sorted((out_dir / 'matches').glob('*/result.json')):
        try:
            result = json.loads(path.read_text(encoding='utf-8'))
        except (OSError, json.JSONDecodeError):
            continue
        results[result['id']] = result
    return results


def run_campaign(campaign, out_dir: Path, workers: int, *, resume=False, retry_failed=False, port_base=20000,
                 only=None, quiet=False):
    tasks = spec.expand(campaign)
    if only:
        tasks = [t for t in tasks if only in t.id]
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest_path = out_dir / 'campaign.json'
    if manifest_path.exists() and not resume:
        raise SystemExit(f'{manifest_path} exists: use --resume to continue this campaign or choose another --out')
    done = load_results(out_dir) if resume else {}
    # 'interrupted' matches are never final; failures are kept unless --retry-failed
    keep = {i for i, r in done.items() if r.get('status') == 'ok' or (r.get('status') != 'interrupted' and not retry_failed)}
    todo = [t for t in tasks if t.id not in keep]
    started = time.time()
    manifest = {'campaign': campaign, 'workers': workers, 'port_base': port_base, 'tasks': len(tasks),
                'environment': runner.environment_info(campaign.get('godot', 'godot')),
                'started_unix': started if not resume else json.loads(manifest_path.read_text()).get('started_unix', started),
                'resumed_unix': [time.time()] if resume else []}
    if resume and manifest_path.exists():
        previous = json.loads(manifest_path.read_text())
        manifest['resumed_unix'] = previous.get('resumed_unix', []) + manifest['resumed_unix']
    manifest_path.write_text(json.dumps(manifest, indent=1), encoding='utf-8')
    stop = threading.Event()
    previous_handlers = {}

    def interrupt(signum, _frame):
        stop.set()
        print(f'\ncampaign: signal {signum}, stopping running matches (resume with --resume)', file=sys.stderr, flush=True)

    for sig in (signal.SIGINT, signal.SIGTERM):
        previous_handlers[sig] = signal.signal(sig, interrupt)

    slots = list(range(workers))
    slot_lock = threading.Lock()
    used_blocks = set()
    results_file = open(out_dir / 'results.jsonl', 'a', encoding='utf-8')
    file_lock = threading.Lock()
    counts = {'ok': 0, 'bad': 0}

    def work(task):
        if stop.is_set():
            return None
        with slot_lock:
            slot = slots.pop(0)
        try:
            if stop.is_set():
                return None
            result = runner.run_match(task, campaign, out_dir, slot, port_base, stop, used_blocks)
        finally:
            with slot_lock:
                slots.append(slot)
        with file_lock:
            results_file.write(json.dumps(result) + '\n')
            results_file.flush()
            counts['ok' if result['status'] == 'ok' else 'bad'] += 1
            if not quiet:
                score = f"{result.get('score_yellow')}-{result.get('score_blue')}"
                print(f"[{counts['ok'] + counts['bad']}/{len(todo)}] {task.id}: {result['status']} score {score} "
                      f"wall {result.get('wall_s')}s rtf {result.get('realtime_factor')}", flush=True)
        return result

    try:
        with ThreadPoolExecutor(max_workers=workers) as pool:
            list(pool.map(work, todo))
    finally:
        results_file.close()
        for sig, handler in previous_handlers.items():
            signal.signal(sig, handler)
    finished = time.time()
    summary = {'tasks': len(tasks), 'kept_from_previous': len(keep & {t.id for t in tasks}), 'run_now': counts['ok'] + counts['bad'],
               'ok': counts['ok'], 'not_ok': counts['bad'], 'interrupted': stop.is_set(), 'workers': workers,
               'wall_s': round(finished - started, 1)}
    manifest['summary'] = summary
    manifest['finished_unix'] = finished
    manifest_path.write_text(json.dumps(manifest, indent=1), encoding='utf-8')
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    run = sub.add_parser('run', help='run a campaign')
    run.add_argument('campaign', type=Path)
    run.add_argument('--out', type=Path, required=True)
    run.add_argument('--workers', type=int, default=1)
    run.add_argument('--resume', action='store_true')
    run.add_argument('--retry-failed', action='store_true', help='with --resume, also redo matches that did not end ok')
    run.add_argument('--port-base', type=int, default=20000)
    run.add_argument('--only', help='run only the tasks whose id contains this text')
    lst = sub.add_parser('list', help='print the tasks')
    lst.add_argument('campaign', type=Path)
    rep = sub.add_parser('report', help='aggregate a finished (or partial) campaign')
    rep.add_argument('out', type=Path)
    args = parser.parse_args(argv)
    if args.command == 'list':
        for task in spec.expand(json.loads(args.campaign.read_text())):
            print(task.id)
        return 0
    if args.command == 'report':
        from . import analyze
        print(analyze.report(args.out))
        return 0
    campaign = json.loads(args.campaign.read_text())
    summary = run_campaign(campaign, args.out, args.workers, resume=args.resume, retry_failed=args.retry_failed,
                           port_base=args.port_base, only=args.only)
    print(json.dumps(summary))
    return 130 if summary['interrupted'] else (0 if summary['not_ok'] == 0 else 1)


if __name__ == '__main__':
    raise SystemExit(main())

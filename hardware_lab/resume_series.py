#!/usr/bin/env python3
"""Resume a provenance-locked series after preserving failed attempts."""
import argparse
import json
from pathlib import Path
import socket
import subprocess
import sys
import time

p = argparse.ArgumentParser()
p.add_argument('directory')
p.add_argument('--runner', default='hardware_lab/range_series.py')
p.add_argument('--max-restarts', type=int, default=8)
a = p.parse_args()
root = Path(a.directory)
manifest = json.loads((root / 'manifest.json').read_text())
for attempt in range(a.max_restarts + 1):
    summary = root / 'summary.json'
    rows = json.loads(summary.read_text()) if summary.exists() else []
    failures = [r for r in rows if r.get('exit') != 0 or r.get('score') is None]
    if failures:
        archive = root / 'failed-attempts.json'
        old = json.loads(archive.read_text()) if archive.exists() else []
        archive.write_text(json.dumps(old + failures, indent=2))
        summary.write_text(json.dumps([r for r in rows if r not in failures], indent=2))
    if len(rows) - len(failures) == len(manifest['seeds']) * len(manifest['profiles']) * 2:
        print('SERIES COMPLETE', flush=True)
        sys.exit(0)
    deadline = time.monotonic() + 180
    while True:
        sockets = []
        try:
            for port in (29765, 29766, 29767, 29768, 29770):
                s = socket.socket(); s.bind(('127.0.0.1', port)); sockets.append(s)
            break
        except OSError:
            if time.monotonic() >= deadline:
                raise
            time.sleep(5)
        finally:
            for s in sockets: s.close()
    command = [sys.executable, a.runner, '--out', str(root), '--seeds', *map(str, manifest['seeds']),
               '--profiles', *manifest['profiles'], '--variant', manifest['variant'], '--resume']
    print('RESTART', attempt, flush=True)
    code = subprocess.call(command)
    print('RUNNER EXIT', code, flush=True)
sys.exit('maximum restarts exceeded')

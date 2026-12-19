"""Run one supervised scenario while sampling CPU and memory of the whole process tree.

    python3 -m validation.run_scenario NAME --config supervisor.json --out DIR
Writes DIR/NAME/{supervisor.log, perf.jsonl (Godot), procs.jsonl (ps samples), summary.json}.
"""
import argparse
import json
import pathlib
import subprocess
import sys
import threading
import time


def sample_processes(stop, path):
    with open(path, 'w') as f:
        while not stop.is_set():
            ps = subprocess.run(['ps', '-axo', 'pid=,ppid=,pcpu=,rss=,command='], capture_output=True, text=True).stdout.splitlines()
            rows = []
            for line in ps:
                parts = line.split(None, 4)
                if len(parts) == 5 and ('godot' in parts[4].lower() or 'examples.' in parts[4] or 'validation.bench' in parts[4] or 'autonomy.program' in parts[4]) and 'ps -axo' not in parts[4]:
                    kind = 'godot' if 'godot' in parts[4].lower() else 'program'
                    rows.append({'pid': int(parts[0]), 'kind': kind, 'cpu': float(parts[2]), 'rss_mb': int(parts[3]) / 1024})
            f.write(json.dumps({'t': time.time(), 'procs': rows}) + '\n')
            f.flush()
            stop.wait(1.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('name')
    ap.add_argument('--config', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--timeout', type=float, default=330)
    args = ap.parse_args()
    out = pathlib.Path(args.out) / args.name
    out.mkdir(parents=True, exist_ok=True)
    cfg = json.loads(pathlib.Path(args.config).read_text())
    cfg['godot_args'] = list(cfg.get('godot_args', [])) + [f'--perf-log={out / "perf.jsonl"}']
    cfg_path = out / 'supervisor.json'
    cfg_path.write_text(json.dumps(cfg, indent=1))
    stop = threading.Event()
    sampler = threading.Thread(target=sample_processes, args=(stop, out / 'procs.jsonl'), daemon=True)
    sampler.start()
    t0 = time.time()
    with open(out / 'supervisor.log', 'w') as log:
        proc = subprocess.run([sys.executable, 'match_supervisor.py', str(cfg_path)], stdout=log, stderr=subprocess.STDOUT, timeout=args.timeout)
    stop.set()
    sampler.join()
    print(args.name, 'exit', proc.returncode, 'wall', round(time.time() - t0, 1))
    return proc.returncode


if __name__ == '__main__':
    sys.exit(main())

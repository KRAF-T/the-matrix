"""Run one supervised scenario while sampling CPU and memory of the whole process tree.

    python3 -m validation.run_scenario NAME --config supervisor.json --out DIR
Writes DIR/NAME/{supervisor.log, perf.jsonl (Godot), procs.jsonl (ps samples), summary.json}.
"""
import argparse
import json
import os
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
                if len(parts) == 5 and ('--sensor-foundations' in parts[4] or 'examples.' in parts[4] or 'validation.bench' in parts[4] or 'autonomy.program' in parts[4]) and 'ps -axo' not in parts[4]:
                    kind = 'godot' if '--sensor-foundations' in parts[4] else 'program'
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
    def machine_state():
        ps = subprocess.run(['ps', '-axo', 'pcpu=,command='], capture_output=True, text=True).stdout.splitlines()
        foreign = sum(float(l.split(None, 1)[0]) for l in ps if 'godot' in l.lower() and '--sensor-foundations' not in l and 'ps -axo' not in l)
        return {'loadavg': os.getloadavg(), 'foreign_godot_cpu_pct': round(foreign, 1), 'total_cpu_pct': round(sum(float(l.split(None, 1)[0]) for l in ps if l.strip()), 1)}
    before = machine_state()
    t0 = time.time()
    with open(out / 'supervisor.log', 'w') as log:
        proc = subprocess.run([sys.executable, 'match_supervisor.py', str(cfg_path)], stdout=log, stderr=subprocess.STDOUT, timeout=args.timeout)
    stop.set()
    sampler.join()
    (out / 'machine.json').write_text(json.dumps({'before': before, 'after': machine_state(), 'cpus': os.cpu_count()}))
    print(args.name, 'exit', proc.returncode, 'wall', round(time.time() - t0, 1))
    return proc.returncode


if __name__ == '__main__':
    sys.exit(main())

"""Run one match in isolation and collect its result."""
from __future__ import annotations

import gzip
import hashlib
import json
import os
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

from . import resources, spec

ROOT = spec.ROOT
_port_lock = threading.Lock()
LOW_RATE_KINDS = {'loop', 'vision', 'estimate', 'lidar', 'clock_offset'}     # everything else is a decision/event


def _git(*args):
    try:
        return subprocess.run(['git', *args], cwd=ROOT, capture_output=True, text=True, timeout=10).stdout.strip()
    except (OSError, subprocess.TimeoutExpired):
        return ''


def environment_info(godot):
    try:
        version = subprocess.run([godot, '--version'], capture_output=True, text=True, timeout=20).stdout.strip()
    except (OSError, subprocess.TimeoutExpired):
        version = 'unknown'
    import platform
    return {'godot': version, 'python': sys.version.split()[0], 'platform': platform.platform(),
            'machine': platform.machine(), 'cpus': os.cpu_count(), 'git_commit': _git('rev-parse', 'HEAD'),
            'git_dirty': bool(_git('status', '--porcelain', '--untracked-files=no'))}


def _sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def decision_digest(log_path):
    """Digest of the decision chronology of a controller log: every event that is not a high-rate sample, with the
    wall-clock fields removed. Returns (sha256, number of events) or (None, 0) when there is no readable log."""
    if not log_path.exists():
        return None, 0
    h = hashlib.sha256()
    n = 0
    for line in log_path.read_text(encoding='utf-8', errors='replace').splitlines():
        try:
            event = json.loads(line)
        except json.JSONDecodeError:
            continue
        if not isinstance(event, dict) or event.get('kind') in LOW_RATE_KINDS:
            continue
        clean = {k: v for k, v in event.items() if 'wall' not in k and not k.endswith('_ms') and k != 'offset_s'}
        h.update(json.dumps(clean, sort_keys=True, separators=(',', ':')).encode())
        n += 1
    return h.hexdigest(), n


def perf_summary(path):
    """Aggregate the per-second records of Godot's ``--perf-log`` into one row per metric: sample-weighted mean,
    worst p95 and max (wall milliseconds unless the key says otherwise), plus memory and frame-rate figures."""
    if not path.exists():
        return None
    series, memory, fps = {}, {'static_mem_mb': 0.0, 'video_mem_mb': 0.0}, []
    for line in path.read_text(encoding='utf-8', errors='replace').splitlines():
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            continue
        if row.get('started') and not row.get('ended'):
            fps.append(row.get('fps', 0.0))
        for key in memory:
            memory[key] = max(memory[key], row.get(key, 0.0))
        for key, value in row.get('perf', {}).items():
            if isinstance(value, dict) and value.get('n'):
                acc = series.setdefault(key, {'n': 0, 'sum': 0.0, 'p95': 0.0, 'max': 0.0})
                acc['n'] += value['n']
                acc['sum'] += value['mean'] * value['n']
                acc['p95'] = max(acc['p95'], value['p95'])
                acc['max'] = max(acc['max'], value['max'])
    keep = ('frame_ms', 'physics_step_ms', 'force_draw_ms', 'bridge_service_ms', 'cmd_apply_ms')
    out = {k: {'n': v['n'], 'mean': round(v['sum'] / v['n'], 3), 'p95_worst': round(v['p95'], 3), 'max': round(v['max'], 3)}
           for k, v in sorted(series.items()) if k.startswith(keep)}
    out.update({k: round(v, 1) for k, v in memory.items()})
    out['fps_mean'] = round(sum(fps) / len(fps), 1) if fps else None
    return out


def parse_supervisor_output(path):
    info = {'score': None, 'lifecycle': [], 'virtual_clock': None, 'rusage': None}
    if not path.exists():
        return info
    decoder = json.JSONDecoder()
    for line in path.read_text(encoding='utf-8', errors='replace').splitlines():
        # Children print status text without a final newline on the same stream: an event can follow it on one line.
        start = line.find('{"event"')
        if start < 0:
            continue
        try:
            event, _ = decoder.raw_decode(line[start:])
        except json.JSONDecodeError:
            continue
        kind = event.get('event')
        if kind == 'score':
            info['score'] = event
        elif kind == 'lifecycle':
            info['lifecycle'].append({'state': event.get('lifecycle'), 'time': event.get('time'),
                                      'end_reason': event.get('end_reason')})
        elif kind == 'virtual_clock':
            info['virtual_clock'] = event
        elif kind == 'rusage':
            info['rusage'] = event
    return info


def run_match(task, campaign, out_dir: Path, slot: int, port_base: int, stop_event, used_blocks):
    """Run one task. Returns the result dict (also written to ``result.json``). Never raises for a failed match."""
    limits = campaign.get('limits', {})
    run_dir = out_dir / 'matches' / task.id
    if run_dir.exists():                       # a previous attempt that never produced a result: keep it, aside
        partial = out_dir / 'partial'
        partial.mkdir(exist_ok=True)
        shutil.move(str(run_dir), str(partial / f'{task.id}-{int(time.time())}'))
    run_dir.mkdir(parents=True)
    with _port_lock:
        block, ports = spec.ports_for_slot(port_base, slot, used_blocks)
        used_blocks.add(block)
    result = {'id': task.id, 'scenario': task.scenario, 'strategy': task.strategy, 'profile': task.profile,
              'seed': task.seed, 'repeat': task.repeat, 'slot': slot, 'ports': ports['command'], 'status': 'error',
              'fidelity': campaign['profiles'][task.profile].get('fidelity', 'reference')}
    started_wall = time.time()
    result['started_unix'] = started_wall
    result['load_start'] = os.getloadavg()[0]
    proc = None
    try:
        config = spec.build(task, campaign, run_dir, ports)
        (run_dir / 'supervisor.json').write_text(json.dumps(config, indent=1), encoding='utf-8')
        profile = campaign['profiles'][task.profile]
        command = [sys.executable, '-u', str(ROOT / 'match_supervisor.py'), str(run_dir / 'supervisor.json')]
        if profile.get('display') == 'xvfb':
            command = ['xvfb-run', '-a', '-s', '-screen 0 1280x720x24'] + command
        cpus = limits.get('cpus_per_match')
        preexec = None
        if cpus and hasattr(os, 'sched_setaffinity'):
            available = sorted(os.sched_getaffinity(0))
            mine = [available[(slot * cpus + i) % len(available)] for i in range(cpus)]
            preexec = lambda: os.sched_setaffinity(0, mine)       # noqa: E731
        elif limits.get('nice') is not None:
            preexec = lambda: os.nice(int(limits['nice']))        # noqa: E731
        env = os.environ.copy()
        env['PYTHONUNBUFFERED'] = '1'
        env['MATRIX_REPORT_RUSAGE'] = '1'          # CPU accounting line (match_supervisor.py)
        out, err = open(run_dir / 'supervisor.out', 'w'), open(run_dir / 'supervisor.err', 'w')
        t0 = time.monotonic()
        proc = subprocess.Popen(command, cwd=ROOT, env=env, stdout=out, stderr=err, start_new_session=True,
                                preexec_fn=preexec)
        deadline = limits.get('task_timeout_wall_s',
                              config['startup_timeout_wall_s'] + config['match_timeout_wall_s'] + 60)
        interval = float(limits.get('sample_interval_s', 1.0))
        max_rss = limits.get('max_rss_mb')
        samples = []
        seen = set()
        reason = None
        with open(run_dir / 'resources.jsonl', 'w') as rfile:
            while proc.poll() is None:
                if stop_event.is_set():
                    reason = 'interrupted'
                elif time.monotonic() - t0 > deadline:
                    reason = 'timeout'
                usage = resources.tree_usage(proc.pid)
                seen.update(usage['pids'])
                gpu = resources.gpu_utilisation()
                row = {'t': round(time.monotonic() - t0, 3), 'rss_mb': round(usage['rss_mb'], 1), 'cpu_s': usage['cpu_s'],
                       'cpu_godot_s': usage['cpu_godot_s'], 'cpu_python_s': usage['cpu_python_s'],
                       'n_proc': usage['n_proc'], 'load1': os.getloadavg()[0],
                       'gpu_util_pct': gpu['util_pct'] if gpu else None}
                samples.append(row)
                rfile.write(json.dumps(row) + '\n')
                if max_rss and usage['rss_mb'] > max_rss and reason is None:
                    reason = 'memory_limit'
                if reason:
                    resources.kill_tree(proc.pid)
                    break
                time.sleep(interval)
        proc.wait()
        wall_s = time.monotonic() - t0
        # Whatever happened, nothing of this match may survive (a controller can outlive a killed supervisor).
        resources.kill_tree(proc.pid, grace=1.0)
        result['leftover_processes_killed'] = len(resources.sweep(seen))
        out.close()
        err.close()
        info = parse_supervisor_output(run_dir / 'supervisor.out')
        result.update({'wall_s': round(wall_s, 3), 'exit_code': proc.returncode, 'resources': resources.summarise(samples, wall_s)})
        if info['rusage']:
            cpu = info['rusage']['user_s'] + info['rusage']['sys_s']
            result['resources']['cpu_s'] = round(cpu, 2)
            result['resources']['cores_mean'] = round(cpu / wall_s, 3)
        end = [e for e in info['lifecycle'] if e['state'] == 'ended']
        sim_s = end[-1]['time'] if end else (info['lifecycle'][-1]['time'] if info['lifecycle'] else 0.0)
        result.update({'sim_s': sim_s, 'end_reason': end[-1]['end_reason'] if end else None,
                       'realtime_factor': round(sim_s / wall_s, 3) if wall_s else None})
        if info['score']:
            detail = info['score'].get('detail', {})
            result.update({'score_yellow': info['score']['yellow'], 'score_blue': info['score']['blue'],
                           'collision_ticks': info['score'].get('collision_ticks'),
                           'score_detail': {t: {k: v for k, v in d.items() if k != 'zones'} for t, d in detail.items()}})
        if info['virtual_clock']:
            vc = info['virtual_clock']
            result['virtual_clock'] = {k: vc[k] for k in ('steps', 'strict', 'forced_steps', 'wall_grant_s', 'wall_barrier_s', 'late')
                                       if k in vc}
        vc = result.get('virtual_clock') or {}
        if reason:
            result['status'] = reason
        elif vc.get('strict') and vc.get('forced_steps'):
            result['status'] = 'invalid'
            result['error'] = [f"strict virtual clock: {vc['forced_steps']} forced synchronisation barrier(s)"]
        elif proc.returncode == 0 and end and result['end_reason'] == 'duration_elapsed':
            result['status'] = 'ok'
        else:
            result['status'] = 'failed'
            result['error'] = (run_dir / 'supervisor.err').read_text(errors='replace').strip().splitlines()[-1:] or None
        trace = run_dir / 'physics_trace.jsonl'
        if trace.exists() and trace.stat().st_size:
            result['trace_sha256'] = _sha256(trace)
            with open(trace, 'rb') as trace_file:
                result['trace_lines'] = sum(1 for _ in trace_file)
            with open(trace, 'rb') as src, gzip.open(str(trace) + '.gz', 'wb', compresslevel=6) as dst:
                shutil.copyfileobj(src, dst)
            trace.unlink()
        ticks = run_dir / 'tick_log.jsonl'
        if ticks.exists():
            with open(ticks, 'rb') as src, gzip.open(str(ticks) + '.gz', 'wb', compresslevel=6) as dst:
                shutil.copyfileobj(src, dst)
            ticks.unlink()
        perf = perf_summary(run_dir / 'perf.jsonl')
        if perf:
            result['perf'] = perf
        decisions = {}
        for log in sorted((run_dir / 'logs').glob('*.jsonl')):          # every program's log: robots, PAMIs, station
            digest, n = decision_digest(log)
            if digest:
                decisions[log.stem] = {'sha256': digest, 'events': n}
        if decisions:
            result['decisions'] = decisions
    except Exception as exc:                      # a broken configuration must not stop the campaign
        result.update({'status': 'error', 'error': f'{type(exc).__name__}: {exc}'})
        if proc is not None and proc.poll() is None:
            resources.kill_tree(proc.pid)
    with _port_lock:
        used_blocks.discard(block)
    result['load_end'] = os.getloadavg()[0]
    result['finished_unix'] = time.time()
    (run_dir / 'result.json').write_text(json.dumps(result, indent=1), encoding='utf-8')
    return result

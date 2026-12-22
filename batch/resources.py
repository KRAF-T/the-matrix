"""Process-tree resource sampling (CPU, RSS, GPU) with no third-party dependency.

``ps`` on macOS, ``/proc`` on Linux. CPU is the cumulative CPU time of the tree (user + system), so the average number
of busy cores over an interval is ``delta cpu / delta wall``; it includes processes that already exited only if they
were still alive at the previous sample, which is why the runner samples every second and also asks the kernel for
the supervisor's own ``RUSAGE_CHILDREN`` at the end.
"""
from __future__ import annotations

import os
import platform
import re
import shutil
import signal
import subprocess
import time

LINUX = platform.system() == 'Linux'
_TICKS = os.sysconf('SC_CLK_TCK') if LINUX else 100


def _parse_cputime(text):
    """``[[dd-]hh:]mm:ss[.ff]`` -> seconds."""
    days = 0
    if '-' in text:
        d, text = text.split('-', 1)
        days = int(d)
    parts = [float(p) for p in text.split(':')]
    seconds = 0.0
    for p in parts:
        seconds = seconds * 60 + p
    return days * 86400 + seconds


def snapshot():
    """{pid: (ppid, rss_kb, cpu_s, command)} for every process the user can see."""
    table = {}
    if LINUX:
        for name in os.listdir('/proc'):
            if not name.isdigit():
                continue
            try:
                with open(f'/proc/{name}/stat', 'rb') as f:
                    raw = f.read().decode('utf-8', 'replace')
                head, tail = raw.rsplit(')', 1)
                comm = head.split('(', 1)[1]
                fields = tail.split()
                ppid, utime, stime, rss_pages = int(fields[1]), int(fields[11]), int(fields[12]), int(fields[21])
                table[int(name)] = (ppid, rss_pages * os.sysconf('SC_PAGE_SIZE') // 1024, (utime + stime) / _TICKS, comm)
            except (OSError, ValueError, IndexError):
                continue
        return table
    out = subprocess.run(['ps', '-A', '-o', 'pid=,ppid=,rss=,time=,comm='], capture_output=True, text=True).stdout
    for line in out.splitlines():
        parts = line.split(None, 4)
        if len(parts) < 5:
            continue
        try:
            table[int(parts[0])] = (int(parts[1]), int(parts[2]), _parse_cputime(parts[3]), os.path.basename(parts[4]))
        except ValueError:
            continue
    return table


def descendants(root, table=None):
    table = table if table is not None else snapshot()
    children = {}
    for pid, (ppid, *_rest) in table.items():
        children.setdefault(ppid, []).append(pid)
    found, stack = [], [root]
    while stack:
        pid = stack.pop()
        if pid in table:
            found.append(pid)
        stack.extend(children.get(pid, []))
    return found


def role(command):
    name = command.lower()
    if 'godot' in name:
        return 'godot'
    if 'python' in name:
        return 'python'
    return 'other'


def tree_usage(root, table=None):
    """Totals over ``root`` and its descendants: rss_mb, cpu_s and per-role cpu_s."""
    table = table if table is not None else snapshot()
    rss = 0
    cpu = {'godot': 0.0, 'python': 0.0, 'other': 0.0}
    pids = descendants(root, table)
    for pid in pids:
        _ppid, rss_kb, cpu_s, command = table[pid]
        rss += rss_kb
        cpu[role(command)] += cpu_s
    return {'n_proc': len(pids), 'rss_mb': rss / 1024.0, 'cpu_s': sum(cpu.values()),
            'cpu_godot_s': cpu['godot'], 'cpu_python_s': cpu['python'], 'pids': pids}


def kill_tree(root, grace=3.0):
    """Terminate ``root`` and everything below it, including processes that started their own session."""
    victims = descendants(root)
    for pid in victims:
        try:
            os.kill(pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            pass
    deadline = time.monotonic() + grace
    while time.monotonic() < deadline and any(_alive(p) for p in victims):
        time.sleep(0.05)
    for pid in descendants(root) + victims:
        try:
            os.kill(pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass


def sweep(seen, grace=1.0):
    """Kill leftovers of a finished match: processes seen in its tree that outlived the supervisor (now children of
    init). Only python/godot processes that were part of the tree are touched."""
    table = snapshot()
    left = [p for p in seen if p in table and role(table[p][3]) in ('godot', 'python') and
            (table[p][0] == 1 or table[p][0] in seen)]
    for pid in left:
        try:
            os.kill(pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            pass
    deadline = time.monotonic() + grace
    while time.monotonic() < deadline and any(_alive(p) for p in left):
        time.sleep(0.05)
    for pid in left:
        if _alive(pid):
            try:
                os.kill(pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass
    return left


def _alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    if LINUX:     # a zombie still answers kill(0)
        try:
            with open(f'/proc/{pid}/stat') as f:
                return f.read().rsplit(')', 1)[1].split()[0] != 'Z'
        except OSError:
            return False
    return True


# -- GPU (system wide: attributing a GPU to one match is not possible with these tools) --------------------------
_gpu_cache = {'t': 0.0, 'value': None}


def gpu_utilisation(max_age=2.0):
    """Percent busy of the GPU, system wide, or None (cached ``max_age`` s: the query itself is not free)."""
    now = time.monotonic()
    if now - _gpu_cache['t'] < max_age:
        return _gpu_cache['value']
    _gpu_cache.update(t=now, value=_gpu_query())
    return _gpu_cache['value']


def _gpu_query():
    """NVIDIA via nvidia-smi, Apple via IOAccelerator."""
    if shutil.which('nvidia-smi'):
        try:
            out = subprocess.run(['nvidia-smi', '--query-gpu=utilization.gpu,memory.used', '--format=csv,noheader,nounits'],
                                 capture_output=True, text=True, timeout=5).stdout
            rows = [[float(x) for x in line.split(',')] for line in out.strip().splitlines()]
            return {'util_pct': max(r[0] for r in rows), 'mem_mb': sum(r[1] for r in rows)}
        except (OSError, ValueError, subprocess.TimeoutExpired):
            return None
    if platform.system() == 'Darwin':
        try:
            out = subprocess.run(['ioreg', '-r', '-d', '1', '-w', '0', '-c', 'IOAccelerator'], capture_output=True,
                                 text=True, timeout=5).stdout
            m = re.search(r'"Device Utilization %"=(\d+)', out)
            return {'util_pct': float(m.group(1))} if m else None
        except (OSError, subprocess.TimeoutExpired):
            return None
    return None


def summarise(samples, wall_s):
    """Reduce a list of {'t','rss_mb','cpu_s',...} rows to the numbers the report uses."""
    if not samples:
        return {}
    cpu_last = samples[-1]['cpu_s']
    gpu = [s['gpu_util_pct'] for s in samples if s.get('gpu_util_pct') is not None]
    return {'peak_rss_mb': round(max(s['rss_mb'] for s in samples), 1),
            'mean_rss_mb': round(sum(s['rss_mb'] for s in samples) / len(samples), 1),
            'cpu_s_observed': round(cpu_last, 2),
            'cpu_godot_s_observed': round(samples[-1]['cpu_godot_s'], 2),
            'cpu_python_s_observed': round(samples[-1]['cpu_python_s'], 2),
            'cores_mean': round(cpu_last / wall_s, 3) if wall_s > 0 else None,
            'gpu_util_mean_pct': round(sum(gpu) / len(gpu), 1) if gpu else None,
            'gpu_util_peak_pct': max(gpu) if gpu else None,
            'samples': len(samples)}

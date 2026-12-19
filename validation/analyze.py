"""Summarize validation scenarios: speed, FPS, CPU, memory, sensor rates, latency, gaps, recording size.

    python3 -m validation.analyze OUT_DIR > summary.json
"""
import json
import pathlib
import statistics
import sys


def lines(path):
    return [json.loads(l) for l in pathlib.Path(path).read_text().splitlines() if l.strip()] if pathlib.Path(path).exists() else []


def analyze(d):
    d = pathlib.Path(d)
    out = {}
    perf = [p for p in lines(d / 'perf.jsonl') if p['started'] and not p['ended']]
    if len(perf) >= 2:
        out['sim_per_wall'] = round((perf[-1]['sim_s'] - perf[0]['sim_s']) / (perf[-1]['wall_s'] - perf[0]['wall_s']), 3)
        fps = [p['fps'] for p in perf]
        out['fps'] = {'mean': round(statistics.mean(fps), 1), 'min': min(fps), 'p5': sorted(fps)[len(fps) // 20]}
        out['godot_static_mem_mb_max'] = round(max(p['static_mem_mb'] for p in perf), 1)
        out['godot_video_mem_mb_max'] = round(max(p['video_mem_mb'] for p in perf), 1)
    procs = lines(d / 'procs.jsonl')
    for kind in ('godot', 'program'):
        cpu, rss = [], []
        for sample in procs:
            rows = [r for r in sample['procs'] if r['kind'] == kind]
            if rows:
                cpu.append(sum(r['cpu'] for r in rows))
                rss.append(sum(r['rss_mb'] for r in rows))
        if cpu:
            out[kind] = {'cpu_pct_mean': round(statistics.mean(cpu), 1), 'cpu_pct_max': round(max(cpu), 1), 'rss_mb_max': round(max(rss), 1)}
    bench = {}
    for f in sorted((d / 'bench').glob('*.json')) if (d / 'bench').exists() else []:
        bench[f.stem] = json.loads(f.read_text())
    if bench:
        out['programs'] = {t: {k: b.get(k) for k in ('rates_hz', 'sequence_gaps', 'max_age_s', 'latency_wall_ms', 'camera_dropped_packets',
                                                       'final_status', 'left_early', 'left_at_sim_s', 'drive_after_end',
                                                       'encoders_after_end_delta_ticks', 'sim_s', 'wall_s', 'clock_offset_error_ms')} for t, b in bench.items()}
    session = d / 'session'
    if session.exists():
        out['recording_bytes'] = sum(f.stat().st_size for f in session.rglob('*') if f.is_file())
    out['screenshots'] = sorted(p.name for p in (d / 'shots').glob('*.png')) if (d / 'shots').exists() else []
    return out


if __name__ == '__main__':
    root = pathlib.Path(sys.argv[1])
    print(json.dumps({p.name: analyze(p) for p in sorted(root.iterdir()) if p.is_dir()}, indent=1))

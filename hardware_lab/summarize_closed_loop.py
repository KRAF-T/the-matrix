#!/usr/bin/env python3
"""Summarize the geometric camera/range closed-loop probe."""
import hashlib
import json
from pathlib import Path
import statistics

ROOT = Path(__file__).resolve().parents[1]
raw = ROOT / 'hardware_lab/results/closed-loop-probe.txt'
line = next(line for line in raw.read_text().splitlines() if line.startswith('CLOSED_LOOP_PROBE '))
data = json.loads(line[len('CLOSED_LOOP_PROBE '):])
summary = {}
for mode in ('camera', 'camera_odom', 'camera_range', 'camera_tof'):
    rows = [r for r in data['results'] if r['mode'] == mode]
    summary[mode] = {'trials': len(rows), 'within_10mm': sum(r['within_10mm'] for r in rows),
                     'mean_final_error_m': statistics.mean(r['final_error_m'] for r in rows),
                     'mean_time_s': statistics.mean(r['time_s'] for r in rows),
                     'reasons': {reason: sum(r['reason'] == reason for r in rows)
                                 for reason in sorted({r['reason'] for r in rows})}}
data['summary'] = summary
data['script_sha256'] = hashlib.sha256((ROOT / 'hardware_lab/closed_loop_probe.gd').read_bytes()).hexdigest()
data['limitations'] = ('Geometric binary ray camera; planar ideal rig with no body collision; '
                       'one-dimensional encoder approximation, no IMU rotation; no physical grasp. '
                       'Five seeds vary slip and sensor noise, not target geometry or lighting.')
(ROOT / 'hardware_lab/results/closed-loop-summary.json').write_text(json.dumps(data, indent=2))
print(json.dumps(summary, indent=2))

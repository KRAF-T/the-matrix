"""Render deterministic scenario scans as a self-contained SVG, without plotting dependencies."""
import json
import math
from pathlib import Path

root = Path(__file__).resolve().parent
scans = json.loads((root / 'results/lidar-fidelity-scans.json').read_text())
panels = [('ideal', 'Ideal static'), ('degraded', 'Degraded, seed 42'),
          ('translated', 'Robot translation'), ('moving_obstacle', 'Moving obstacle')]
out = ['<svg xmlns="http://www.w3.org/2000/svg" width="880" height="470" viewBox="0 0 880 470">',
       '<rect width="100%" height="100%" fill="#101820"/>']
for j, (key, title) in enumerate(panels):
    cx, cy = 110 + 220*j, 245
    out.append(f'<text x="{cx}" y="40" text-anchor="middle" fill="white" font-family="sans-serif" font-size="15">{title}</text>')
    for r in (40, 80):
        out.append(f'<circle cx="{cx}" cy="{cy}" r="{r}" fill="none" stroke="#415562"/>')
    out.append(f'<circle cx="{cx}" cy="{cy}" r="3" fill="#ffcf66"/>')
    for i, d in enumerate(scans[key]):
        if d <= 0 or d > 2:
            continue
        a = 2 * math.pi * i / len(scans[key])
        x, y = cx + d*40*math.sin(a), cy - d*40*math.cos(a)
        out.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="1.5" fill="#78f5a9"/>')
    out.append(f'<text x="{cx}" y="370" text-anchor="middle" fill="#ccd6df" font-family="sans-serif" font-size="12">rings: 1 m and 2 m</text>')
out.append('<text x="440" y="425" text-anchor="middle" fill="#ccd6df" font-family="sans-serif" font-size="12">Sensor-frame points; each moving scan retains its individual acquisition pose.</text></svg>')
(root / 'results/lidar-fidelity-scans.svg').write_text('\n'.join(out))

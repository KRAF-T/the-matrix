"""Minimal SVG line charts (no plotting dependency in the project)."""
from __future__ import annotations

import html
import math

PALETTE = ["#2563eb", "#dc2626", "#16a34a", "#d97706", "#7c3aed", "#0891b2", "#be185d", "#4b5563"]


def _ticks(lo, hi, n=5):
    if hi <= lo:
        hi = lo + 1.0
    raw = (hi - lo) / n
    mag = 10 ** math.floor(math.log10(raw))
    step = min((m * mag for m in (1, 2, 2.5, 5, 10) if m * mag >= raw), default=raw)
    start = math.floor(lo / step) * step
    out = []
    v = start
    while v <= hi + 1e-12:
        if v >= lo - 1e-12:
            out.append(round(v, 10))
        v += step
    return out


def line_chart(series, *, title, xlabel, ylabel, width=640, height=360, xlim=None, ylim=None, hlines=(),
               equal_aspect=False):
    """series: list of (label, [(x, y), ...]). hlines: list of (y, label). Returns SVG text."""
    pts = [p for _, s in series for p in s if p[1] is not None and math.isfinite(p[1])]
    if not pts:
        pts = [(0, 0), (1, 1)]
    x0, x1 = xlim or (min(p[0] for p in pts), max(p[0] for p in pts))
    y0, y1 = ylim or (min(min(p[1] for p in pts), *(h[0] for h in hlines)) if hlines else min(p[1] for p in pts),
                      max(max(p[1] for p in pts), *(h[0] for h in hlines)) if hlines else max(p[1] for p in pts))
    if x1 <= x0:
        x1 = x0 + 1
    if y1 <= y0:
        y1 = y0 + 1
    pad = 0.05 * (y1 - y0)
    if not ylim:
        y0, y1 = y0 - pad, y1 + pad
    left, right, top, bottom = 64, 150, 32, 44
    w, h = width - left - right, height - top - bottom
    if equal_aspect:
        sx = w / (x1 - x0)
        sy = h / (y1 - y0)
        s = min(sx, sy)
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        x0, x1 = cx - w / s / 2, cx + w / s / 2
        y0, y1 = cy - h / s / 2, cy + h / s / 2

    def X(x):
        return left + (x - x0) / (x1 - x0) * w

    def Y(y):
        return top + h - (y - y0) / (y1 - y0) * h

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}" '
           'font-family="Helvetica, Arial, sans-serif" font-size="11">',
           f'<rect width="{width}" height="{height}" fill="white"/>',
           f'<text x="{left}" y="18" font-size="13" font-weight="bold">{html.escape(title)}</text>']
    for tx in _ticks(x0, x1):
        out.append(f'<line x1="{X(tx):.1f}" y1="{top}" x2="{X(tx):.1f}" y2="{top + h}" stroke="#eee"/>')
        out.append(f'<text x="{X(tx):.1f}" y="{top + h + 14}" text-anchor="middle" fill="#555">{tx:g}</text>')
    for ty in _ticks(y0, y1):
        out.append(f'<line x1="{left}" y1="{Y(ty):.1f}" x2="{left + w}" y2="{Y(ty):.1f}" stroke="#eee"/>')
        out.append(f'<text x="{left - 6}" y="{Y(ty) + 4:.1f}" text-anchor="end" fill="#555">{ty:g}</text>')
    out.append(f'<rect x="{left}" y="{top}" width="{w}" height="{h}" fill="none" stroke="#999"/>')
    out.append(f'<text x="{left + w / 2}" y="{height - 8}" text-anchor="middle">{html.escape(xlabel)}</text>')
    out.append(f'<text x="14" y="{top + h / 2}" text-anchor="middle" transform="rotate(-90 14 {top + h / 2})">'
               f'{html.escape(ylabel)}</text>')
    for y, label in hlines:
        if y0 <= y <= y1:
            out.append(f'<line x1="{left}" y1="{Y(y):.1f}" x2="{left + w}" y2="{Y(y):.1f}" stroke="#888" '
                       'stroke-dasharray="4 3"/>')
            out.append(f'<text x="{left + w - 4}" y="{Y(y) - 3:.1f}" text-anchor="end" fill="#666">{html.escape(label)}</text>')
    out.append(f'<clipPath id="plot"><rect x="{left}" y="{top}" width="{w}" height="{h}"/></clipPath>')
    for i, (label, s) in enumerate(series):
        color = PALETTE[i % len(PALETTE)]
        path = " ".join(f"{X(x):.1f},{Y(y):.1f}" for x, y in s if y is not None and math.isfinite(y))
        if path:
            out.append(f'<polyline clip-path="url(#plot)" fill="none" stroke="{color}" stroke-width="1.6" points="{path}"/>')
        ly = top + 12 + 16 * i
        out.append(f'<line x1="{left + w + 10}" y1="{ly - 4}" x2="{left + w + 28}" y2="{ly - 4}" stroke="{color}" stroke-width="2"/>')
        out.append(f'<text x="{left + w + 32}" y="{ly}">{html.escape(label)}</text>')
    out.append("</svg>")
    return "\n".join(out)

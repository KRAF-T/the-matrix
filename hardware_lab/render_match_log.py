#!/usr/bin/env python3
"""Render evaluation logs as an annotated replay (camera frames not recorded)."""
import argparse
from pathlib import Path
import sys

import cv2
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autonomy.evaluation import load_jsonl
from autonomy.visualize import Timeline, W, H, render_frame, text


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('run', type=Path)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--fps', type=float, default=5.0)
    args = p.parse_args()
    if args.fps <= 0:
        p.error('fps must be positive')
    log = load_jsonl(args.run / 'controller.jsonl')
    truth = Timeline(load_jsonl(args.run / 'evaluation' / 'ground_truth.jsonl'))
    est = Timeline([r for r in log if r.get('kind') == 'estimate'])
    vision = Timeline([r for r in log if r.get('kind') == 'vision' and r.get('camera') == 'robot'])
    lidar = Timeline([r for r in log if r.get('kind') == 'lidar'])
    notable = [r for r in log if r.get('kind') in ('transition', 'grasp_result', 'release', 'target', 'failure')]
    end = max(r['t'] for r in log)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(str(args.out), cv2.VideoWriter_fourcc(*'mp4v'), args.fps, (W, H))
    if not writer.isOpened():
        raise RuntimeError('video writer unavailable')
    try:
        t = 0.0
        target = None
        while t <= end:
            for item in notable:
                if item['kind'] == 'target' and item['t'] <= t:
                    target = item
            events = [f"{r['t']:.1f}s {r['kind']}: {r.get('state') or r.get('detail') or r.get('reason') or ''}"
                      for r in notable if r['t'] <= t]
            frame = render_frame(t, est.at(t), vision.at(t), lidar.at(t), truth.at(t), events, None,
                                 {'target': target} if target else {}, True)
            text(frame, 'REPLAY FROM LOGS - camera not recorded', (650, 145), (255, 255, 255), 0.6)
            writer.write(frame)
            t += 1.0 / args.fps
    finally:
        writer.release()
    print(args.out)


if __name__ == '__main__':
    main()

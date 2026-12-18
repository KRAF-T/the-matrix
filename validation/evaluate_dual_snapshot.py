"""Offline-only provisional zone inspection of a separate evaluation snapshot."""
import argparse
import json
from math import cos, sin
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    args = parser.parse_args()
    snapshot = json.loads(args.snapshot.read_text())
    data = snapshot['evaluation']
    print('Snapshot time:', snapshot['time'])
    for team, name in [('yellow', 'robot_position_godot_m'), ('blue', 'opponent_position_godot_m')]:
        print(team, 'robot centre:', data[name])
    # Central wall rectangles measured from the simulator texture: x magnitudes
    # 0.55..0.75 m, z -0.2..0.2 m. Axis-aligned boxes provide only a broad-phase
    # overlap, especially when stones are rotated; this is not official scoring.
    for i, stone in enumerate(data['stones']):
        x, _, z = stone['position_godot_m']
        yaw = stone['rotation_godot_rad'][1]
        ex = .16 * abs(cos(yaw)) + .055 * abs(sin(yaw))
        ez = .16 * abs(sin(yaw)) + .055 * abs(cos(yaw))
        side = 1 if x >= 0 else -1
        lo, hi = ((.55, .75) if side > 0 else (-.75, -.55))
        overlap = x + ex >= lo and x - ex <= hi and z + ez >= -.2 and z - ez <= .2
        if overlap:
            contained = x - ex >= lo and x + ex <= hi and z - ez >= -.2 and z + ez <= .2
            print('candidate overlap:', i, 'centre:', [x, z], 'yaw:', yaw, 'AABB contained:', contained)


if __name__ == '__main__':
    main()

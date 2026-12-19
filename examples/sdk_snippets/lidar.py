"""LiDAR: read one scan, convert it to x/y points in the robot frame and print a small ASCII map.

Run: python3 -m examples.sdk_snippets.lidar
Angles: ``angle_min_rad + i * angle_increment_rad`` in the lidar frame (counter-clockwise positive,
0 = robot forward; the nominal increment is negative, i.e. the scan sweeps clockwise).
"""
import math
import time

from ._common import connect


def main():
    robot = connect(__doc__)
    with robot:
        sensors = robot.start_sensors()
        while sensors.latest('lidar') is None:
            time.sleep(0.05)
        scan = sensors.latest('lidar')
        points = []
        for i, (distance, valid) in enumerate(zip(scan.distances_m, scan.valid_points)):
            if not valid:
                continue                                # no return, out of range or blind sector
            angle = scan.angle_min_rad + i * scan.angle_increment_rad
            points.append((distance * math.cos(angle), distance * math.sin(angle)))   # x forward, y left
        print(f'scan {scan.scan_id}: {len(points)}/{len(scan.distances_m)} valid points, '
              f'range {scan.min_range_m}-{scan.max_range_m} m, {sensors.rate_hz("lidar"):.1f} Hz, '
              f'age {sensors.age_s("lidar"):.2f} s')
        if points:
            nearest = min(points, key=lambda p: math.hypot(*p))
            print(f'nearest obstacle at x={nearest[0]:+.2f} m (forward), y={nearest[1]:+.2f} m (left)')
        size, scale = 21, 3.0 / 10            # 21x21 cells covering +-3 m
        grid = [[' '] * size for _ in range(size)]
        for x, y in points:
            col, row = round(size // 2 - y / scale), round(size // 2 - x / scale)
            if 0 <= col < size and 0 <= row < size:
                grid[row][col] = '#'
        grid[size // 2][size // 2] = 'R'
        print('\n'.join(''.join(r) for r in grid), '\n(top = robot forward, scale 0.3 m per cell)')


if __name__ == '__main__':
    main()

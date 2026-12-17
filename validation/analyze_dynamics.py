"""Analyze Godot scene telemetry. Run after dynamics_scenarios.gd for each profile.

Requires matplotlib. Inputs default to /tmp/wheel-scenarios-{profile}.json.
"""
import json
import math
from collections import defaultdict
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path('validation/results/dynamics')
OUT.mkdir(parents=True, exist_ok=True)
R, LEVER, DT = .042, .2135, 1 / 120


def analyze(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[row['scenario']].append(row)
    result, traces = {}, {}
    for name, items in groups.items():
        x, z, yaw = 0., (-.7 if name == 'border' else 0.), 0.
        previous_ticks = [0] * 4
        previous_seq = None
        last_pos = [0., 0., z]
        last_vel = [0., 0., 0.]
        truth_by_time = {}
        odom = []
        errors_a, errors_g = [], []
        seen_imu = set()
        for row in items:
            time_key = round(row['time'], 6)
            pos = row['position']
            v = [(pos[i] - last_pos[i]) / DT for i in range(3)]
            a = [(v[i] - last_vel[i]) / DT for i in range(3)]
            angle = row['yaw']
            truth_by_time[time_key] = (-math.sin(angle) * a[0] - math.cos(angle) * a[2], row['velocity'][2])
            last_pos, last_vel = pos, v
            enc = row['encoder']
            if enc and enc['metadata']['sequence'] != previous_seq:
                previous_seq = enc['metadata']['sequence']
                ticks = enc['cumulative_ticks']
                dl = [(ticks[i] - previous_ticks[i]) * 2 * math.pi * R / enc['ticks_per_revolution'] for i in range(4)]
                previous_ticks = ticks[:]
                right = (dl[0] - dl[1] - dl[2] + dl[3]) / 4
                forward = sum(dl) / 4
                dyaw = (-dl[0] - dl[1] + dl[2] + dl[3]) / (4 * LEVER)
                yaw += dyaw
                x += math.cos(yaw) * right - math.sin(yaw) * forward
                z += -math.sin(yaw) * right - math.cos(yaw) * forward
            odom.append((x, z, yaw))
            imu = row['imu']
            if imu:
                meta = imu['metadata']
                seq = meta['sequence']
                t = round(meta['acquisition_time_s'], 6)
                if seq not in seen_imu and t in truth_by_time:
                    seen_imu.add(seq)
                    truth_a, truth_g = truth_by_time[t]
                    errors_a.append(imu['specific_force_m_s2'][0] - truth_a)
                    errors_g.append(imu['angular_velocity_rad_s'][2] - truth_g)
        last = items[-1]
        rms = lambda xs: math.sqrt(sum(x*x for x in xs) / len(xs)) if xs else None
        result[name] = {'position_error_m': math.hypot(x - last['position'][0], z - last['position'][2]),
                        'heading_error_rad': abs((yaw - last['yaw'] + math.pi) % (2 * math.pi) - math.pi),
                        'imu_forward_accel_rmse_m_s2': rms(errors_a), 'imu_yaw_rate_rmse_rad_s': rms(errors_g),
                        'final_actual_m': [last['position'][0], last['position'][2]],
                        'final_odometry_m': [x, z], 'stall_samples': sum(r['stalled'] for r in items)}
        traces[name] = (items, odom)
    return result, traces


def main():
    results, traces = {}, {}
    for profile in ('ideal', 'nominal', 'stress'):
        rows = json.loads(Path('/tmp/wheel-scenarios-' + profile + '.json').read_text())
        results[profile], traces[profile] = analyze(rows)
    stress = json.loads(Path('/tmp/wheel-scenarios-stress.json').read_text())
    repeat = json.loads(Path('/tmp/wheel-scenarios-repeat.json').read_text())
    repeat_fields = ['position', 'yaw', 'actual', 'requested', 'surface']
    matches = all(a[k] == b[k] for a, b in zip(stress, repeat) for k in repeat_fields)
    for a, b in zip(stress, repeat):
        for sensor, fields in [('encoder', ['cumulative_ticks']), ('imu', ['specific_force_m_s2', 'angular_velocity_rad_s'])]:
            matches &= all(a[sensor].get(k) == b[sensor].get(k) for k in fields)
    results['repeatability'] = {'rows': len(stress), 'same_length': len(stress) == len(repeat), 'physical_and_sensor_values_identical': bool(matches)}
    (OUT / 'summary.json').write_text(json.dumps(results, indent=2) + '\n')
    fig, axes = plt.subplots(1, 3, figsize=(13, 4))
    for i, scenario in enumerate(('straight_braking', 'lateral_slip', 'combined')):
        ax = axes[i]
        for profile in ('ideal', 'nominal', 'stress'):
            rows, odom = traces[profile][scenario]
            ax.plot([r['position'][0] for r in rows], [r['position'][2] for r in rows], label=profile + ' actual')
            ax.plot([r[0] for r in odom], [r[1] for r in odom], '--', label=profile + ' encoder')
        ax.set(title=scenario, xlabel='world x (m)', ylabel='world z (m)')
        ax.axis('equal'); ax.grid(True, alpha=.3)
    axes[-1].legend(fontsize=7)
    fig.tight_layout(); fig.savefig(OUT / 'trajectories.png', dpi=160); plt.close(fig)
    fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
    rows, _ = traces['stress']['straight_braking']
    t = [r['time'] for r in rows]
    axes[0].plot(t, [r['requested'][0] for r in rows], label='requested')
    axes[0].plot(t, [r['actual'][0] for r in rows], label='actual')
    # Finite difference of fresh cumulative measurements; gaps include dropped samples.
    et, ev, prev = [], [], None
    for r in rows:
        e = r['encoder']
        if e and (prev is None or e['metadata']['sequence'] != prev['metadata']['sequence']):
            if prev is not None:
                dt = e['metadata']['acquisition_time_s'] - prev['metadata']['acquisition_time_s']
                if dt > 0:
                    et.append(e['metadata']['acquisition_time_s'])
                    ev.append((e['cumulative_ticks'][0]-prev['cumulative_ticks'][0])*2*math.pi/e['ticks_per_revolution']/dt)
            prev = e
    axes[0].plot(et, ev, alpha=.55, label='encoder inferred')
    axes[0].set_ylabel('wheel 0 (rad/s)'); axes[0].legend()
    axes[1].plot(t, [r['velocity'][1] for r in rows], label='actual forward')
    axes[1].plot(t, [r['wheel_inferred'][1] for r in rows], label='wheel inferred')
    axes[1].set_ylabel('body speed (m/s)'); axes[1].legend()
    axes[2].plot(t, [r['imu'].get('specific_force_m_s2', [0,0,0])[0] for r in rows], label='IMU (delivered)')
    previous_v = 0.
    truth_a = []
    for r in rows:
        v = r['velocity'][1]
        truth_a.append((v - previous_v) / DT)
        previous_v = v
    axes[2].plot(t, truth_a, alpha=.7, label='actual forward acceleration')
    axes[2].set_ylabel('m/s²'); axes[2].legend()
    rotation, _ = traces['stress']['rotation']
    axes[3].plot([r['time'] for r in rotation], [r['velocity'][2] for r in rotation], label='actual yaw rate')
    axes[3].plot([r['time'] for r in rotation], [r['imu'].get('angular_velocity_rad_s', [0,0,0])[2] for r in rotation], label='IMU (delivered)')
    axes[3].set_ylabel('yaw rate (rad/s)'); axes[3].set_xlabel('simulation time (s)'); axes[3].legend()
    for ax in axes: ax.grid(True, alpha=.3)
    fig.tight_layout(); fig.savefig(OUT / 'stress-straight-timeseries.png', dpi=160); plt.close(fig)
    print(json.dumps(results, indent=2))

if __name__ == '__main__':
    main()

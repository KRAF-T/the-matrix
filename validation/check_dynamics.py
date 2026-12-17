"""Assert physical relationships in the recorded Godot scenario outputs."""
import json
from collections import defaultdict
from pathlib import Path


def groups(profile):
    out = defaultdict(list)
    for row in json.loads(Path('/tmp/wheel-scenarios-' + profile + '.json').read_text()):
        out[row['scenario']].append(row)
    return out


def displacement(rows):
    a, b = rows[0]['position'], rows[-1]['position']
    return ((a[0]-b[0])**2 + (a[2]-b[2])**2)**.5


def run():
    expected = {'stationary', 'straight_braking', 'lateral', 'rotation', 'combined', 'square',
                'reduced_traction', 'lateral_slip', 'one_wheel', 'border', 'blockage', 'recovery', 'payload'}
    for profile in ('ideal', 'nominal', 'stress'):
        g = groups(profile)
        assert set(g) == expected and all(len(v) == 180 for v in g.values())
        assert displacement(g['stationary']) < 1e-5
        assert displacement(g['blockage']) < 1e-5
        assert abs(g['blockage'][-1]['actual'][0]) > 1
        assert any(row['stalled'] for row in g['border'])
        assert abs(g['border'][-1]['actual'][0]) < .01
        assert g['reduced_traction'][-1]['surface'] == [0.35] * 4
        assert g['recovery'][30]['surface'] == [0.35] * 4 and g['recovery'][-1]['surface'] == [1.] * 4
        assert all(not ({'position', 'velocity', 'slip'} & set(r['imu'])) for r in g['combined'])
    g = groups('ideal')
    assert displacement(g['lateral_slip']) < .5 * displacement(g['lateral'])
    # Ideal steady lateral motion and ideal steady lateral slip have the same
    # accelerometer reading despite different ground speeds and equal wheel speeds.
    a, b = g['lateral'][140], g['lateral_slip'][140]
    assert a['actual'] == b['actual']
    assert abs(a['velocity'][0] - b['velocity'][0]) > .1
    assert abs(a['imu']['specific_force_m_s2'][0] - b['imu']['specific_force_m_s2'][0]) < .02
    assert abs(a['imu']['specific_force_m_s2'][1] - b['imu']['specific_force_m_s2'][1]) < .02
    print('Scenario physical relationships verified for all profiles')

if __name__ == '__main__':
    run()

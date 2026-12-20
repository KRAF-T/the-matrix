#!/usr/bin/env python3
"""End-to-end opt-in match hardware test, including dual-team isolation."""
import argparse
import json
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from match_sdk import MatchRobot


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--command-port', type=int, default=28966)
    p.add_argument('--stream-port', type=int, default=28965)
    args = p.parse_args()
    ports = [args.command_port, args.command_port + 1, args.stream_port, args.stream_port + 3]
    if len(set(ports)) != 4:
        p.error('ports overlap')
    # Refuse to attach to an already-running simulator.
    sockets = []
    try:
        for port in ports:
            probe = socket.socket()
            probe.bind(('127.0.0.1', port))
            sockets.append(probe)
    finally:
        for probe in sockets:
            probe.close()
    config = json.loads((ROOT / 'examples/configs/dual-team-reduced.json').read_text())
    config['simulation']['experimental_hardware'] = {
        'yellow': {'front_tof': {'rows': 2, 'columns': 3},
                   'front_range': {'frequency_hz': 5, 'latency_s': 0.1, 'position_m': [0, 0.07, 0]}},
        'blue': {'front_tof': {'enabled': False}},
    }
    with tempfile.TemporaryDirectory(prefix='cdr-match-hardware-') as tmp:
        tmp = Path(tmp)
        config_path = tmp / 'sensor.json'
        config_path.write_text(json.dumps(config))
        with (tmp / 'stdout.log').open('w') as log:
            cmd = ['godot', '--headless', '--log-file', str(tmp / 'godot.log'), '--path', str(ROOT), '--',
                   '--sensor-foundations', '--dual-robot', '--experimental-range-sensors',
                   '--sensor-config=' + str(config_path), '--command-port=' + str(args.command_port),
                   '--stream-port=' + str(args.stream_port)]
            proc = subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline:
                    if proc.poll() is not None:
                        raise RuntimeError('Godot exited before opening ports')
                    try:
                        with socket.create_connection(('127.0.0.1', args.command_port), timeout=.2):
                            break
                    except OSError:
                        time.sleep(.1)
                else:
                    raise TimeoutError('Godot did not open the command port')
                with MatchRobot('yellow', command_port=args.command_port, camera_port=args.stream_port) as yellow, \
                     MatchRobot('blue', command_port=args.command_port + 1, camera_port=args.stream_port + 3) as blue:
                    y = {x['id']: x for x in yellow.configuration['experimental_hardware_sensors']}
                    b = {x['id']: x for x in blue.configuration['experimental_hardware_sensors']}
                    assert 'experimental_hardware' not in yellow.configuration['simulation']
                    assert 'experimental_hardware' not in blue.configuration['simulation']
                    assert (y['front_tof']['rows'], y['front_tof']['columns']) == (2, 3)
                    assert y['front_range']['frequency_hz'] == 5 and y['front_range']['latency_s'] == .1
                    assert 'front_tof' not in b
                    yellow.ready()
                    blue.ready()
                    time.sleep(.8)
                    ys = yellow.experimental_hardware_samples()
                    bs = blue.experimental_hardware_samples()
                    assert {s['id'] for s in ys} == {'front_range', 'front_tof', 'front_contact'}
                    assert {s['id'] for s in bs} == {'front_range', 'front_contact'}
                    assert all(s['team'] == 'yellow' for s in ys) and all(s['team'] == 'blue' for s in bs)
                    allowed = {'id', 'team', 'timestamp_s', 'available_at_s', 'frame', 'sequence',
                               'distance_m', 'status', 'rows', 'columns', 'distances_m', 'statuses', 'active'}
                    assert all(set(s) <= allowed for s in ys + bs)
                    assert all(len(s['distances_m']) == 6 for s in ys if s['id'] == 'front_tof')
                    print('PASS dual match hardware configuration, identity and physical samples')
            finally:
                proc.terminate()
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()


if __name__ == '__main__':
    main()

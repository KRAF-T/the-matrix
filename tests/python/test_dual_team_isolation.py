"""Opt-in graphical test: per-team sensor ownership, cross-team refusals, no ground truth, independent disconnect.

    RUN_CAMERA_GRAPHICAL=1 python3 -m unittest tests/python/test_dual_team_isolation.py

Starts a real, graphical Godot (central_camera_owner = "per_team", team tokens enabled) and checks the data
really received on each team's endpoints, not only their metadata.
"""
import json
import os
import socket
import subprocess
import tempfile
import threading
import time
import unittest
from pathlib import Path

from camera_stream import frames
from sensor_foundations.simulation import SimulationConnection
from test_dual_lifecycle_integration import ports

TRUTH_ACTIONS = ('evaluation', 'camera_truth', 'recording_mode', 'recording_barrier')
FORBIDDEN_KEYS = {'odometry', 'evaluation', 'camera_truth', 'opponent', 'opponent_position_godot_m', 'stones', 'truth', 'pose'}


def raw_request(port, payload, timeout=2.0):
    with socket.create_connection(('127.0.0.1', port), timeout=timeout) as sock, sock.makefile('rb') as reader:
        sock.sendall(json.dumps(payload).encode() + b'\n')
        line = reader.readline()
        return json.loads(line) if line else None


def collect(port, token, store, stop, min_frames=60):
    """Receive frames from one camera endpoint until stop is set; keep identity data and a few images."""
    try:
        source = frames(port, timeout=20, token=token)
        for frame in source:
            for name, jpeg in frame.jpeg.items():
                info = frame.camera_metadata[name]
                record = store.setdefault(name, {'sequences': [], 'times': [], 'owners': set(), 'match_sessions': set(), 'sessions': set(),
                                                'calibrations': set(), 'sizes': set(), 'images': set(), 'info_keys': set(), 'first_jpeg': jpeg})
                record['sequences'].append(frame.camera_sequences[name])
                record['times'].append(frame.time_s)
                record['owners'].add(info['owner_id'])
                record['match_sessions'].add(info['match_session_id'])
                record['sessions'].add(frame.session_id)
                record['calibrations'].add(frame.calibration_ids[name])
                record['sizes'].add((info['width'], info['height']))
                record['images'].add(hash(jpeg))
                record['info_keys'].update(info)
                record['jpeg_framing'] = jpeg.startswith(b'\xff\xd8') and jpeg.endswith(b'\xff\xd9')
            store['_frames'] = store.get('_frames', 0) + 1
            if stop.is_set():
                break
        source.close()
    except Exception as exc:                  # surfaced by the test through store['_error']
        store['_error'] = repr(exc)


@unittest.skipUnless(os.environ.get('RUN_CAMERA_GRAPHICAL') == '1', 'requires graphical Godot and local TCP ports')
class DualTeamIsolationTest(unittest.TestCase):
    def test_ownership_refusals_truth_and_disconnect(self):
        command, stream = ports(1), ports(3)
        while {command, command + 1} & {stream, stream + 3}:
            command, stream = ports(1), ports(3)
        tokens = {'yellow': 'y' * 64, 'blue': 'b' * 64}
        env = os.environ.copy()
        env.update(MATRIX_YELLOW_TOKEN=tokens['yellow'], MATRIX_BLUE_TOKEN=tokens['blue'])
        env.pop('MATRIX_ROBOT_TOKEN', None)
        proc = subprocess.Popen(['godot', '--path', '.', '--log-file', '/tmp/dual-team-isolation.log', '--', '--sensor-foundations',
                                 '--dual-robot', '--controller-auth', '--clean', f'--command-port={command}', f'--stream-port={stream}',
                                 '--sensor-config=res://examples/configs/dual-team-symmetry.json'],
                                env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: (proc.terminate(), proc.wait(timeout=10)) if proc.poll() is None else None)
        for _ in range(200):
            try:
                socket.create_connection(('127.0.0.1', command), timeout=1).close()
                break
            except OSError:
                self.assertIsNone(proc.poll(), 'simulator exited before listening')
                time.sleep(.1)
        time.sleep(.3)
        endpoints = {'yellow': (command, stream), 'blue': (command + 1, stream + 3)}

        # 1. A token only opens its own team's command and camera endpoints.
        for owner, other in (('yellow', 'blue'), ('blue', 'yellow')):
            command_port, camera_port = endpoints[other]
            with socket.create_connection(('127.0.0.1', command_port), timeout=2) as sock, sock.makefile('rb') as reader:
                sock.sendall(json.dumps({'action': 'authenticate', 'token': tokens[owner]}).encode() + b'\n')
                self.assertFalse(json.loads(reader.readline())['ok'], f'{owner} token accepted on {other} command port')
                self.assertEqual(reader.readline(), b'')
            time.sleep(.1)
            with socket.create_connection(('127.0.0.1', camera_port), timeout=2) as sock:
                sock.sendall(json.dumps({'action': 'authenticate', 'token': tokens[owner]}).encode() + b'\n')
                sock.settimeout(3)
                self.assertEqual(sock.recv(4), b'', f'{owner} token accepted on {other} camera port')
            time.sleep(.1)
            with self.assertRaises(RuntimeError):
                SimulationConnection(port=command_port, timeout=2, token=tokens[owner])
            time.sleep(.1)
        for owner in ('yellow', 'blue'):                                  # no token at all
            self.assertFalse(raw_request(endpoints[owner][0], {'action': 'status'})['ok'])
            time.sleep(.1)

        connections = {owner: SimulationConnection(port=endpoints[owner][0], timeout=3, token=tokens[owner]) for owner in tokens}
        for connection in connections.values():
            self.addCleanup(connection.close)

        calibrations = {owner: connections[owner].calibrations() for owner in connections}
        session = {owner: calibrations[owner][0] for owner in calibrations}
        cal = {owner: calibrations[owner][1] for owner in calibrations}

        # 2. No ground truth: every privileged action is refused and no privileged key appears in any reply.
        for owner, connection in connections.items():
            for action in TRUTH_ACTIONS + ('odometry', 'opponent', 'stones', 'pose'):
                try:
                    reply = connection.request(action)
                    self.fail(f'{owner}: privileged action {action} was accepted: {sorted(reply)[:6]}')
                except RuntimeError:
                    pass
            status = connection.request('status')
            self.assertFalse(FORBIDDEN_KEYS & set(status), f'{owner}: status carries {FORBIDDEN_KEYS & set(status)}')
            self.assertFalse(FORBIDDEN_KEYS & set(connection.configuration), f'{owner}: configuration carries ground truth')

        self.assertNotEqual(session['yellow'], session['blue'])
        for owner in cal:
            self.assertEqual(set(cal[owner]), {'central', 'lateral', 'robot'})
        self.assertNotEqual(cal['yellow']['central'].calibration_id, cal['blue']['central'].calibration_id)
        self.assertNotEqual(cal['yellow']['central'].parent_from_optical, cal['blue']['central'].parent_from_optical)

        # 3. Real data on both endpoints at once, then the yellow program disconnects while blue keeps going.
        stores = {'yellow': {}, 'blue': {}}
        stops = {'yellow': threading.Event(), 'blue': threading.Event()}
        threads = {owner: threading.Thread(target=collect, args=(endpoints[owner][1], tokens[owner], stores[owner], stops[owner]), daemon=True)
                   for owner in tokens}
        for thread in threads.values():
            thread.start()
        connections['yellow'].start()
        connections['blue'].start()
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline and min(stores[o].get('_frames', 0) for o in stores) < 90:
            for connection in connections.values():
                connection.request('drive', forward=-0.5, right=0.0, turn=0.0)     # back away so every view changes
            time.sleep(.2)
        for owner, store in stores.items():
            self.assertNotIn('_error', store, owner)
            self.assertGreaterEqual(store.get('_frames', 0), 60, f'{owner} received too few frame groups')
            self.assertEqual({k for k in store if not k.startswith('_')}, {'central', 'lateral', 'robot'}, owner)
            for name, record in ((k, v) for k, v in store.items() if not k.startswith('_')):
                where = f'{owner}/{name}'
                self.assertEqual(record['owners'], {owner}, where)
                self.assertEqual(record['match_sessions'], {connections[owner].match_session_id}, where)
                self.assertEqual(record['sessions'], {session[owner]}, where)
                self.assertEqual(record['calibrations'], {cal[owner][name].calibration_id}, where)
                self.assertEqual(record['sizes'], {(cal[owner][name].width, cal[owner][name].height)}, where)
                self.assertTrue(record['jpeg_framing'], where)
                self.assertEqual(record['sequences'], sorted(set(record['sequences'])), f'{where}: sequences must increase')
                self.assertEqual(record['times'], sorted(record['times']), f'{where}: timestamps must not go backwards')
                self.assertGreater(len(record['images']), 1, f'{where}: frames must change over time')
                self.assertFalse(FORBIDDEN_KEYS & record['info_keys'], f'{where}: ground truth in frame metadata')
        # The two central cameras are two different cameras: different calibration and different pixels.
        self.assertNotEqual(stores['yellow']['central']['first_jpeg'], stores['blue']['central']['first_jpeg'])
        self.assertNotEqual(stores['yellow']['lateral']['first_jpeg'], stores['blue']['lateral']['first_jpeg'])
        # Sensors other than cameras belong to the same team too.
        for owner, connection in connections.items():
            samples = connection.sensor_samples()
            self.assertTrue(samples, f'{owner}: no LiDAR/IMU/encoder samples')
            for sample in samples:
                self.assertEqual((sample.metadata.owner_id, sample.metadata.match_session_id), (owner, connection.match_session_id))
                self.assertEqual(sample.metadata.session_id, session[owner])

        before = {name: len(r['sequences']) for name, r in stores['blue'].items() if not name.startswith('_')}
        time_before = connections['blue'].request('status')['time']
        stops['yellow'].set()                      # yellow program disconnects (camera and command links)
        threads['yellow'].join(timeout=10)
        connections['yellow'].close()
        time.sleep(3)
        status = connections['blue'].request('status')
        self.assertGreater(status['time'], time_before, 'blue match clock stopped when yellow disconnected')
        self.assertFalse(status['ended'])
        connections['blue'].request('drive', forward=0.0, right=0.0, turn=0.0)
        after = {name: len(r['sequences']) for name, r in stores['blue'].items() if not name.startswith('_')}
        for name in before:
            self.assertGreater(after[name], before[name], f'blue {name} stopped after yellow disconnect')
        self.assertNotIn('_error', stores['blue'])
        stops['blue'].set()
        threads['blue'].join(timeout=10)


if __name__ == '__main__':
    unittest.main()

"""Capture/replay an experimental, explicitly incomplete two-robot session.

The capture process occupies both controller endpoints and runs idle robots. It
is a debugging tool, not lossless recording or a match supervisor.
"""
import argparse
import json
import math
import os
import threading
import time
from pathlib import Path

from sensor_foundations.match_recording import MatchReplaySource, MatchSessionRecorder, validate_match_recording
from sensor_foundations.simulation import SimulationConnection, SimulationSensorSource


def capture(args):
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 100:
        raise ValueError('seconds must be within (0, 100]')
    if not math.isfinite(args.wall_timeout) or args.wall_timeout <= 0:
        raise ValueError('wall timeout must be positive')
    connections, sources, threads = {}, {}, []
    stop = threading.Event()
    errors = []
    writer = None
    shared_overwrites = 0
    try:
        for owner, port, camera in [('yellow', args.command_port, args.camera_port),
                                    ('blue', args.command_port + 1, args.camera_port + 3)]:
            token = os.environ.get('MATRIX_YELLOW_TOKEN' if owner == 'yellow' else 'MATRIX_BLUE_TOKEN', '')
            connections[owner] = SimulationConnection(port=port, timeout=5, token=token)
            sources[owner] = SimulationSensorSource(connections[owner], camera_port=camera)
        wire = {owner: source.session_id for owner, source in sources.items()}
        # The current simulator uses the yellow ID and that ID suffixed '-blue'.
        if wire['blue'] != wire['yellow'] + '-blue':
            raise ValueError('controller endpoints do not belong to one dual session')
        calibrations = {owner: dict(source.calibrations) for owner, source in sources.items()}
        sharing = connections['yellow'].configuration.get('simulation', {}).get('central_camera_owner') == 'both'
        if sharing:
            if 'central' in calibrations['yellow']:
                if 'central' not in calibrations['blue'] or calibrations['blue']['central'] != calibrations['yellow']['central']:
                    raise ValueError('shared camera calibration differs between controllers')
                wire['shared'] = wire['yellow']
                calibrations['shared'] = {'central': calibrations['yellow'].pop('central')}
                calibrations['blue'].pop('central')
        writer = MatchSessionRecorder(args.session, match_session_id=wire['yellow'], source_sessions=wire,
                                      configuration={owner: conn.configuration for owner, conn in connections.items()},
                                      calibrations=calibrations)

        def consume(owner):
            try:
                for sample in sources[owner].measurements():
                    if stop.is_set():
                        break
                    actual_owner = sample.metadata.owner_id or owner
                    if actual_owner == 'shared' and owner == 'blue':
                        # One physical acquisition is stored only once.
                        continue
                    writer.write(actual_owner, sample)
            except Exception as exc:
                errors.append(f'{owner}: {type(exc).__name__}: {exc}')
                stop.set()

        for owner in ('yellow', 'blue'):
            threads.append(threading.Thread(target=consume, args=(owner,), daemon=True))
            threads[-1].start()
        for conn in connections.values():
            conn.start()
        start = time.monotonic()
        writer.event('match', 'lifecycle', 0., {'state': 'started', 'capture': 'unverified'})
        while not stop.wait(.1):
            if time.monotonic() - start > args.wall_timeout:
                raise TimeoutError('wall-clock capture timeout')
            states = {owner: conn.request('status') for owner, conn in connections.items()}
            shared_overwrites = states['blue'].get('shared_camera_overwrites', 0)
            if any(state.get('recording_state') == 'aborted' for state in states.values()):
                raise RuntimeError('simulator recording aborted')
            for owner, state in states.items():
                writer.event(owner, 'actuator', state['time'], state['gripper'])
            if states['yellow']['ended'] or states['yellow']['time'] >= args.seconds:
                writer.event('match', 'lifecycle', states['yellow']['time'],
                             {'state': 'ended' if states['yellow']['ended'] else 'capture_stopped'})
                break
        if errors:
            raise RuntimeError('; '.join(errors))
    finally:
        stop.set()
        for owner, source in sources.items():
            try:
                source.close()
            except Exception as exc:
                errors.append(f'{owner} sensor cleanup: {type(exc).__name__}: {exc}')
        for thread in threads:
            thread.join(timeout=5)
            if thread.is_alive():
                errors.append('sensor consumer did not stop')
        try:
            if writer is not None:
                # No trustworthy dual completion barrier or camera backpressure exists yet.
                writer.close(source_dropped=sum(source.dropped_packets for source in sources.values()))
        finally:
            for owner, conn in connections.items():
                try:
                    conn.close()
                except Exception as exc:
                    errors.append(f'{owner} connection cleanup: {type(exc).__name__}: {exc}')
    if errors:
        raise RuntimeError('; '.join(errors))
    print(json.dumps({'session': str(args.session), 'status': 'incomplete',
                      'reason': 'dual completion barrier and lossless capture unavailable',
                      'camera_receiver_drops': {owner: source.dropped_packets for owner, source in sources.items()},
                      'blue_shared_camera_overwrites': shared_overwrites}, indent=2))
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='action', required=True)
    rec = sub.add_parser('capture')
    rec.add_argument('session', type=Path)
    rec.add_argument('--command-port', type=int, default=8766)
    rec.add_argument('--camera-port', type=int, default=8765)
    rec.add_argument('--seconds', type=float, default=100.)
    rec.add_argument('--wall-timeout', type=float, default=300.)
    replay = sub.add_parser('replay')
    replay.add_argument('session', type=Path)
    replay.add_argument('--owner', choices=('yellow', 'blue', 'shared'))
    replay.add_argument('--sensor', action='append')
    val = sub.add_parser('validate')
    val.add_argument('session', type=Path)
    args = parser.parse_args()
    if args.action == 'capture':
        return capture(args)
    if args.action == 'validate':
        errors = validate_match_recording(args.session)
        print(json.dumps({'valid': not errors, 'errors': errors}, indent=2))
        return bool(errors)
    source = MatchReplaySource(args.session, owners=[args.owner] if args.owner else None, sensors=args.sensor)
    counts = {}
    for observation in source.observations():
        key = (observation.owner, observation.measurement.metadata.sensor_id)
        counts[key] = counts.get(key, 0) + 1
    print(json.dumps([{'owner': owner, 'sensor': sensor, 'count': count}
                      for (owner, sensor), count in sorted(counts.items())], indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

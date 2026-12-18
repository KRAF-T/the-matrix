"""Record, inspect, validate, compare and replay sensor sessions."""
import argparse
import hashlib
import json
import platform
import subprocess
import time
import threading
from dataclasses import asdict
from pathlib import Path

from sensor_foundations.contracts import RobotCommand, to_json
from sensor_foundations.recording import ReplaySensorSource, SessionRecorder, inspect_session, validate_session, reconcile_barrier


def record(args):
    from sensor_foundations.simulation import SimulationConnection, SimulationSensorSource
    config = json.loads(Path(args.config).read_text())
    try:
        commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.CalledProcessError):
        commit = None
    try:
        dirty = subprocess.call(['git', 'diff', '--quiet', 'HEAD', '--'], stderr=subprocess.DEVNULL) != 0
    except OSError:
        dirty = None
    robot = SimulationConnection(host=args.host, port=args.command_port, timeout=20)
    sensors = SimulationSensorSource(robot, camera_port=args.camera_port, lossless=True)
    if robot.configuration != config:
        sensors.close()
        robot.close()
        raise ValueError('simulator configuration differs from --config')
    recorder = SessionRecorder(args.session, configuration=robot.configuration, calibrations=sensors.calibrations,
        metadata={'git_commit': commit, 'git_tracked_files_modified': dirty, 'software_version': 'sensor-record-replay-v2',
                  'python': platform.python_version(), 'session_id': sensors.session_id,
                  'random_seed': config.get('simulation', {}).get('random_seed')},
        ground_truth_enabled=args.ground_truth)
    last_command = last_truth = 0.0
    monitor_errors = []
    barrier = []
    barrier_requested = threading.Event()
    def monitor():
        try:
            while not sensors._stop.wait(.05):
                status = robot.request('status')
                if status.get('recording_state') == 'aborted':
                    raise RuntimeError('simulator aborted recording: ' + status.get('recording_error', 'unknown error'))
                if status['ended'] or status['time'] >= args.seconds:
                    barrier_requested.set()
                    barrier.append(robot.request('recording_barrier')['barrier'])
                    deadline = time.monotonic() + args.drain_timeout
                    expected = {key: count for key, count in barrier[0]['expected'].items() if count}
                    while time.monotonic() < deadline and not sensors._stop.is_set():
                        if recorder.counts == expected:
                            break
                        status = robot.request('status')
                        if status.get('recording_state') == 'aborted':
                            raise RuntimeError('simulator aborted recording: ' + status.get('recording_error', 'unknown error'))
                        sensors._stop.wait(.02)
                    sensors._stop.set()
                    return
        except Exception as error:
            monitor_errors.append(error)
            sensors._stop.set()
    completed = False
    normal_exit = False
    try:
        robot.request('recording_mode')
        robot.start()
        monitor_thread = threading.Thread(target=monitor, daemon=True)
        monitor_thread.start()
        for sample in sensors.measurements():
            if sample.metadata.session_id != sensors.session_id:
                raise ValueError('measurement belongs to another session')
            recorder.write(sample)
            now = time.monotonic()
            if not barrier_requested.is_set() and args.forward is not None and now - last_command >= .2:
                command = RobotCommand(forward=args.forward)
                try:
                    robot.send(command)
                except RuntimeError:
                    if not barrier_requested.is_set() and not robot.request('status')['ended']:
                        raise
                else:
                    recorder.event('command', sample.metadata.acquisition_time_s, asdict(command))
                    last_command = now
            if not barrier_requested.is_set() and args.ground_truth and now - last_truth >= .2:
                evaluation = robot.request('evaluation')
                recorder.event('ground_truth', evaluation['time'], evaluation['evaluation'])
                last_truth = now
        normal_exit = True
    except BaseException as error:
        recorder._info('recording_error', f'{type(error).__name__}: {error}')
        raise
    finally:
        source_closed = False
        try:
            sensors.close()
            source_closed = True
        except BaseException as error:
            recorder._info('recording_error', f'{type(error).__name__}: {error}')
            raise
        finally:
            try:
                if 'monitor_thread' in locals():
                    monitor_thread.join(timeout=3)
                if monitor_errors:
                    recorder._info('recording_error', str(monitor_errors[0]))
                if barrier:
                    recorder._info('completion_barrier', barrier[0])
                    reconciled, accounting = reconcile_barrier(barrier[0], sensors.session_id, recorder.counts, recorder.gaps, sensors.dropped_packets)
                    completed = normal_exit and source_closed and not monitor_errors and reconciled
                    recorder._info('loss_accounting', accounting)
                recorder.close(complete=completed)
            finally:
                robot.close()
    if monitor_errors:
        raise RuntimeError('recording monitor failed') from monitor_errors[0]
    print(json.dumps(inspect_session(args.session), indent=2))
    return 0 if completed else 1


def compare(left, right):
    def fingerprints(path):
        return [(sample.metadata.sensor_id, sample.metadata.sequence, sample.metadata.acquisition_time_s,
                 type(sample).__name__, hashlib.sha256(to_json(sample).encode()).hexdigest())
                for sample in ReplaySensorSource(path).measurements()]
    a, b = fingerprints(left), fingerprints(right)
    return {'equal_measurements': a == b, 'left_count': len(a), 'right_count': len(b)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='action', required=True)
    rec = sub.add_parser('record')
    rec.add_argument('session')
    rec.add_argument('--config', default='sensor_config.json')
    rec.add_argument('--host', default='127.0.0.1')
    rec.add_argument('--command-port', type=int, default=8766)
    rec.add_argument('--camera-port', type=int, default=8765)
    rec.add_argument('--seconds', type=float, default=100)
    rec.add_argument('--drain-timeout', type=float, default=5.0)
    rec.add_argument('--forward', type=float)
    rec.add_argument('--ground-truth', action='store_true')
    for name in ('inspect', 'validate', 'stats', 'replay'):
        p = sub.add_parser(name)
        p.add_argument('session')
        if name == 'replay':
            p.add_argument('--speed', type=float, default=1.0)
            p.add_argument('--realtime', action='store_true')
            p.add_argument('--sensor', action='append')
            p.add_argument('--start', type=float)
            p.add_argument('--end', type=float)
    cmp = sub.add_parser('compare')
    cmp.add_argument('session')
    cmp.add_argument('other')
    args = parser.parse_args()
    if args.action == 'record':
        return record(args)
    if args.action in ('inspect', 'stats'):
        info = inspect_session(args.session)
        print(json.dumps(info if args.action == 'inspect' else info['sensors'], indent=2))
    elif args.action == 'validate':
        errors = validate_session(args.session)
        print(json.dumps({'valid': not errors, 'errors': errors}, indent=2))
        return int(bool(errors))
    elif args.action == 'compare':
        result = compare(args.session, args.other)
        print(json.dumps(result, indent=2))
        return int(not result['equal_measurements'])
    else:
        source = ReplaySensorSource(args.session, mode='realtime' if args.realtime else 'offline', speed=args.speed,
                                    sensors=args.sensor, start=args.start, end=args.end)
        for sample in source.measurements():
            print(json.dumps({'sensor': sample.metadata.sensor_id, 'sequence': sample.metadata.sequence,
                              'acquisition_time_s': sample.metadata.acquisition_time_s}))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

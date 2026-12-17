"""Record, inspect, validate, compare and replay sensor sessions."""
import argparse
import hashlib
import json
import platform
import sqlite3
import subprocess
import time
import threading
from dataclasses import asdict
from pathlib import Path

from sensor_foundations.contracts import RobotCommand, to_json
from sensor_foundations.recording import ReplaySensorSource, SessionRecorder, inspect_session, validate_session


def record(args):
    from sensor_foundations.simulation import SimulationConnection, SimulationSensorSource
    config = json.loads(Path(args.config).read_text())
    try:
        commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.CalledProcessError):
        commit = None
    robot = SimulationConnection(host=args.host, port=args.command_port, timeout=20)
    sensors = SimulationSensorSource(robot, camera_port=args.camera_port)
    recorder = SessionRecorder(args.session, configuration=config, calibrations=sensors.calibrations,
        metadata={'git_commit': commit, 'software_version': 'sensor-record-replay-v1',
                  'python': platform.python_version(), 'session_id': sensors.session_id,
                  'random_seed': config.get('simulation', {}).get('random_seed')},
        ground_truth_enabled=args.ground_truth)
    started = time.monotonic()
    last_command = last_truth = 0.0
    monitor_errors = []
    def monitor():
        try:
            while not sensors._stop.wait(.1):
                status = robot.request("status")
                if status["ended"] or status["time"] >= args.seconds:
                    sensors._stop.wait(.5)
                    sensors._stop.set()
                    return
        except Exception as error:
            monitor_errors.append(error)
            sensors._stop.set()
    try:
        robot.start()
        monitor_thread = threading.Thread(target=monitor, daemon=True)
        monitor_thread.start()
        for sample in sensors.measurements():
            recorder.write(sample)
            now = time.monotonic()
            if args.forward is not None and now - last_command >= .2:
                command = RobotCommand(forward=args.forward)
                robot.send(command)
                recorder.event('command', sample.metadata.acquisition_time_s, asdict(command))
                last_command = now
            if args.ground_truth and now - last_truth >= .2:
                evaluation = robot.request('evaluation')
                recorder.event('ground_truth', evaluation['time'], evaluation['evaluation'])
                last_truth = now
    finally:
        sensors.close()
        if "monitor_thread" in locals():
            monitor_thread.join(timeout=3)
        # The simulator can silently lose initial and trailing samples. Until it
        # exposes source counters, completion cannot honestly be certified.
        recorder._info('source_dropped_packets', sensors.dropped_packets)
        recorder._info('incomplete_reason', 'simulator transport has no end-to-end loss accounting')
        recorder.close()
        robot.close()
    if monitor_errors:
        raise RuntimeError("recording monitor failed") from monitor_errors[0]
    print(json.dumps(inspect_session(args.session), indent=2))
    return 1


def compare(left, right):
    def fingerprints(path):
        with sqlite3.connect(f'file:{(Path(path) / "session.sqlite3").resolve()}?mode=ro', uri=True) as db:
            return list(db.execute('SELECT sensor,sequence,acquisition,kind,sha256 FROM measurements ORDER BY acquisition,ordinal'))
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

"""Measure experimental, incomplete headless dual capture and replay."""
import argparse
import json
from pathlib import Path
import platform
import sqlite3
import subprocess
import sys
import time

from sensor_foundations.match_recording import MatchReplaySource, validate_match_recording
from sensor_foundations.simulation import SimulationConnection
from validation.benchmark_dual_headless import unused_pair


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', required=True, type=Path, help='New directory for captured data')
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.session.exists():
        raise FileExistsError(args.session)
    command, stream = unused_pair(1), unused_pair(3)
    while {command, command + 1} & {stream, stream + 3}:
        command, stream = unused_pair(1), unused_pair(3)
    proc = subprocess.Popen(['godot', '--headless', '--fixed-fps', '120', '--path', '.',
                             '--log-file', '/tmp/dual-record-benchmark.log', '--',
                             '--sensor-foundations', '--dual-robot', '--clean',
                             f'--command-port={command}', f'--stream-port={stream}'],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        deadline = time.monotonic() + 15
        while True:
            try:
                probe = SimulationConnection(port=command, timeout=1)
                probe.close()
                break
            except OSError:
                if proc.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError('simulator failed to start')
                time.sleep(.05)
        time.sleep(.1)
        started = time.monotonic()
        run = subprocess.run([sys.executable, 'sensor_match_session.py', 'capture', str(args.session),
                              '--command-port', str(command), '--camera-port', str(stream),
                              '--seconds', '100', '--wall-timeout', '300'],
                             capture_output=True, text=True, timeout=330)
        elapsed = time.monotonic() - started
        if run.returncode:
            raise RuntimeError(run.stdout + run.stderr)
        replay_start = time.monotonic()
        counts = {}
        for item in MatchReplaySource(args.session).observations():
            key = item.owner + ':' + item.measurement.metadata.sensor_id
            counts[key] = counts.get(key, 0) + 1
        replay_seconds = time.monotonic() - replay_start
        database = args.session / 'match.sqlite3'
        size = database.stat().st_size
        with sqlite3.connect(database) as db:
            first, last = db.execute('SELECT min(acquisition),max(acquisition) FROM measurements').fetchone()
        result = {'platform': platform.platform(), 'mode': 'experimental incomplete idle headless dual capture',
                  'capture_stdout': json.loads(run.stdout), 'recorded_time_range_s': [first, last],
                  'wall_s': elapsed, 'database_bytes': size,
                  'database_bytes_per_wall_second': size / elapsed,
                  'replay_wall_s': replay_seconds, 'counts': counts,
                  'validation_errors': validate_match_recording(args.session),
                  'limitations': ['No live dual completion barrier', 'No graphical camera frames in headless mode',
                                  'Capture occupies both controller endpoints; robots are idle',
                                  'SQLite size includes metadata and events; not a lossless throughput benchmark']}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result, indent=2))
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=10)


if __name__ == '__main__':
    main()

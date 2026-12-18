"""Measure an unrecorded dual headless 100 s match; run from repository root."""
import argparse
import json
import platform
import socket
import subprocess
import time
from pathlib import Path

from sensor_foundations.simulation import SimulationConnection


def unused_pair(offset):
    for _ in range(100):
        with socket.socket() as first:
            first.bind(('127.0.0.1', 0))
            port = first.getsockname()[1]
            if port + offset > 65535:
                continue
            try:
                with socket.socket() as second:
                    second.bind(('127.0.0.1', port + offset))
                    return port
            except OSError:
                continue
    raise RuntimeError('no free port pair')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=300)
    args = parser.parse_args()
    command, stream = unused_pair(1), unused_pair(3)
    while {command, command + 1} & {stream, stream + 3}:
        command, stream = unused_pair(1), unused_pair(3)
    process = subprocess.Popen(['godot', '--headless', '--fixed-fps', '120', '--path', '.',
                                '--log-file', '/tmp/dual-headless-benchmark.log', '--',
                                '--sensor-foundations', '--dual-robot', '--clean',
                                f'--command-port={command}', f'--stream-port={stream}'],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    connections = []
    try:
        deadline = time.monotonic() + 15
        while True:
            try:
                connections.append(SimulationConnection(port=command, timeout=5))
                break
            except OSError:
                if process.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError('Godot failed to listen')
                time.sleep(.05)
        connections.append(SimulationConnection(port=command + 1, timeout=5))
        for conn in connections:
            conn.calibrations()
        for conn in connections:
            conn.start()
        start = time.monotonic()
        last, counts, gaps = [{}, {}], [{}, {}], [{}, {}]
        rss_kib = []
        cpu_percent = []
        status = None
        while time.monotonic() - start < args.timeout:
            for i, conn in enumerate(connections):
                for sample in conn.sensor_samples():
                    key = sample.metadata.sensor_id
                    sequence = sample.metadata.sequence
                    if key not in last[i] and sequence != 0:
                        gaps[i][key] = gaps[i].get(key, 0) + sequence
                    elif key in last[i] and sequence != last[i][key] + 1:
                        gaps[i][key] = gaps[i].get(key, 0) + max(0, sequence - last[i][key] - 1)
                    last[i][key] = sequence
                    counts[i][key] = counts[i].get(key, 0) + 1
            status = connections[0].request('status')
            result = subprocess.run(['ps', '-o', 'rss=,%cpu=', '-p', str(process.pid)],
                                    capture_output=True, text=True, check=True).stdout.split()
            if len(result) == 2:
                rss_kib.append(int(result[0]))
                cpu_percent.append(float(result[1]))
            if status['ended']:
                break
            time.sleep(.1)
        elapsed = time.monotonic() - start
        if not status or not status['ended']:
            raise TimeoutError('match did not end before wall-clock deadline')
        result = {'platform': platform.platform(), 'python': platform.python_version(),
                  'mode': 'headless, dual, unrecorded, fixed-fps 120, idle controllers',
                  'simulated_s': status['time'], 'wall_s': elapsed,
                  'simulated_seconds_per_wall_second': status['time'] / elapsed,
                  'peak_sampled_rss_kib': max(rss_kib, default=None),
                  'mean_sampled_cpu_percent': sum(cpu_percent) / len(cpu_percent) if cpu_percent else None,
                  'sensors': {team: {'counts': counts[i], 'missing_sequences_observed': gaps[i]}
                              for i, team in enumerate(('yellow', 'blue'))},
                  'limitations': ['No camera frames in headless mode', 'No recording',
                                  'CPU and RSS are sampled process statistics, not system totals',
                                  'Final unobserved gaps are not detectable without a completion barrier']}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result, indent=2))
    finally:
        for conn in connections:
            conn.close()
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=10)


if __name__ == '__main__':
    main()

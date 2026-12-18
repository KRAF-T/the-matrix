"""Measure rendered EVT5 delivery; requires a graphical Godot renderer.

Run from the repository root: python3 validation/benchmark_camera_profiles.py
Results reflect one host/run and are not a calibrated camera or CV benchmark.
"""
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
from camera_stream import frames
from match_api import Robot


def unused_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def run(profile, count, output, effects=None):
    config = json.loads((ROOT / "sensor_config.json").read_text())
    for name in config["simulation"]["cameras"]:
        config["simulation"]["cameras"][name] = {"enabled": name == "central", "profile": profile}
    if effects is not None:
        config["simulation"]["cameras"]["central"]["effects"] = effects
    stream_port, bridge_port = unused_port(), unused_port()
    while bridge_port == stream_port:
        bridge_port = unused_port()
    with tempfile.TemporaryDirectory() as tmp:
        config_path = Path(tmp) / "config.json"
        config_path.write_text(json.dumps(config))
        command = ["godot", "--path", str(ROOT), "--", "--sensor-foundations", "--clean",
                   f"--sensor-config={config_path}", f"--stream-port={stream_port}", f"--bridge-port={bridge_port}"]
        with open(Path(tmp) / "godot.log", "w+") as log:
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 30
                while True:
                    try:
                        robot = Robot(bridge_port)
                        break
                    except OSError:
                        if process.poll() is not None or time.monotonic() > deadline:
                            log.flush(); log.seek(0)
                            raise RuntimeError(f"Godot did not start: {log.read()}")
                        time.sleep(.1)
                with robot:
                    robot.start()
                    received = []
                    with __import__('contextlib').closing(frames(stream_port, timeout=60)) as stream:
                        for i in range(count + 2):
                            frame = next(stream)
                            now = time.monotonic()
                            if i < 2:  # discard startup readback
                                continue
                            received.append((now, frame.time_s, frame.camera_sequences['central'], len(frame.jpeg['central'])))
                            if i == 2:
                                (output / (profile + '.jpg')).write_bytes(frame.jpeg['central'])
                                metadata = frame.camera_metadata['central']
                        rss = subprocess.check_output(['ps', '-o', 'rss=', '-p', str(process.pid)], text=True).strip()
                first, last = received[0], received[-1]
                wall = last[0] - first[0]
                sim = last[1] - first[1]
                return {'profile': profile, 'width': metadata['width'], 'height': metadata['height'],
                        'scheduled_hz': config['simulation']['camera_profiles'][profile].get('hz', 30),
                        'received_frames': len(received), 'wall_interval_s': wall,
                        'simulation_interval_s': sim, 'delivered_hz': (len(received)-1)/wall,
                        'acquisition_hz_sim': (last[2]-first[2])/sim,
                        'real_time_factor': sim/wall, 'sequence_gaps': last[2]-first[2]-(len(received)-1),
                        'jpeg_bytes_mean': sum(x[3] for x in received)/len(received), 'godot_rss_kib_at_end': int(rss)}
            finally:
                process.terminate()
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill(); process.wait()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--count', type=int, default=20)
    parser.add_argument('--output', type=Path, default=ROOT / 'validation' / 'camera-profiles')
    parser.add_argument('--effects-json', type=Path, help='JSON object with physical effects settings')
    args = parser.parse_args()
    effects = json.loads(args.effects_json.read_text()) if args.effects_json else None
    if args.count < 2:
        parser.error('--count must be at least 2')
    args.output.mkdir(parents=True, exist_ok=True)
    results = []
    for profile in ('legacy', 'development', 'intermediate', 'hawkeye_reference'):
        result = run(profile, args.count, args.output, effects)
        results.append(result)
        print(json.dumps(result), flush=True)
    (args.output / 'results.json').write_text(json.dumps(results, indent=2) + '\n')


if __name__ == '__main__':
    main()

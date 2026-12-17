"""Exercise a captured camera JPEG with a separate recording-branch checkout.

This is a storage/replay compatibility check, not a live barrier or loss test.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import resource
import sys
import tempfile
import time

parser = argparse.ArgumentParser()
parser.add_argument('recording_root', type=Path)
parser.add_argument('--frames', type=int, default=10)
parser.add_argument('--sample', type=Path, default=Path(__file__).parent / 'camera-profiles/hawkeye_reference.jpg')
args = parser.parse_args()
sys.path.insert(0, str(args.recording_root.resolve()))
from sensor_foundations.contracts import CameraCalibration, CameraFrame, Metadata
from sensor_foundations.recording import SessionRecorder, ReplaySensorSource, validate_session

jpeg = args.sample.read_bytes()
identity = ((1., 0., 0., 0.), (0., 1., 0., 0.), (0., 0., 1., 0.), (0., 0., 0., 1.))
focal = 3472 / (2 * math.tan(math.radians(76) / 2))
cal = CameraCalibration('sample-cal', 4624, 3472, ((focal, 0., 2312.), (0., focal, 1736.), (0., 0., 1.)), 'none', (), 'world', identity)
with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / 'recording'
    writer = SessionRecorder(path, configuration={'description': 'captured sample, repeated'}, calibrations={'central': cal})
    start = time.perf_counter()
    for i in range(args.frames):
        frame = CameraFrame(Metadata('camera_central', i, i / 10., 'camera_central', session_id='sample'),
                            'central', 'jpeg', 4624, 3472, 'sample-cal', jpeg)
        writer.write(frame)
    writer.close(complete=True)
    write_s = time.perf_counter() - start
    size = (path / 'session.sqlite3').stat().st_size
    start = time.perf_counter()
    errors = validate_session(path)
    validate_s = time.perf_counter() - start
    start = time.perf_counter()
    replay = list(ReplaySensorSource(path).measurements())
    replay_s = time.perf_counter() - start
    if errors or len(replay) != args.frames or any(f.image != jpeg for f in replay):
        raise RuntimeError(f'Record/replay mismatch: {errors}')
    print(json.dumps({'frames': args.frames, 'jpeg_bytes': len(jpeg), 'jpeg_sha256': hashlib.sha256(jpeg).hexdigest(),
                      'sqlite_bytes': size, 'record_s': write_s, 'validate_s': validate_s, 'replay_s': replay_s,
                      'peak_rss_native_units': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                      'limitation': 'Repeated previously captured image; no live capture, barrier or loss validation.'}, indent=2))

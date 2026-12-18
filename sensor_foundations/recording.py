"""Portable SQLite recordings and deterministic, Godot-independent replay."""
from __future__ import annotations

import hashlib
import json
import math
import threading
import sqlite3
import time
from dataclasses import asdict, replace
from pathlib import Path

from .contracts import CameraCalibration, CameraFrame, ImuSample, LidarScan, WheelEncoderSample, from_json, to_json

TYPES = {cls.__name__: cls for cls in (CameraFrame, ImuSample, LidarScan, WheelEncoderSample)}
FORMAT_VERSION = 2
SUPPORTED_VERSIONS = (1, 2)


def _digest(payload, image):
    digest = hashlib.sha256(payload.encode('utf-8'))
    if image is not None:
        digest.update(image)
    return digest.hexdigest()


def _decode(kind, payload, image, version):
    sample = from_json(TYPES[kind], payload)
    if version == 2:
        if isinstance(sample, CameraFrame):
            if image is None or sample.image:
                raise ValueError('invalid camera BLOB')
            sample = replace(sample, image=image)
        elif image is not None:
            raise ValueError('unexpected image BLOB')
    return sample


def reconcile_barrier(barrier, session_id, counts, gaps, dropped_packets):
    """Account for every scheduled identity in a frozen simulator session."""
    expected = {key: int(count) for key, count in barrier['expected'].items() if count}
    received = dict(counts)
    sensors = expected.keys() | received.keys()
    missing = {key: expected.get(key, 0) - received.get(key, 0) for key in sensors
               if expected.get(key, 0) != received.get(key, 0)}
    result = {'expected': expected, 'recorded': received, 'count_difference': missing,
              'sequence_discontinuities': list(gaps), 'receiver_dropped_packets': dropped_packets,
              'session_matches': barrier['session_id'] == session_id}
    complete = not missing and not gaps and not dropped_packets and result['session_matches']
    return complete, result


class SessionRecorder:
    """Synchronous writer: a slow disk backpressures the caller, never drops rows.

    Source-side drops are detected by sequence discontinuities after the first
    observation of a sensor. A crash leaves the session explicitly incomplete.
    """
    def __init__(self, path, *, configuration, calibrations, metadata=None, ground_truth_enabled=False):
        path = Path(path)
        path.mkdir(parents=True, exist_ok=False)
        self.path = path
        self.db = sqlite3.connect(path / 'session.sqlite3')
        self.db.executescript('''
            CREATE TABLE info (key TEXT PRIMARY KEY, value TEXT NOT NULL);
            CREATE TABLE measurements (ordinal INTEGER PRIMARY KEY, sensor TEXT NOT NULL,
                sequence INTEGER NOT NULL, acquisition REAL NOT NULL, kind TEXT NOT NULL,
                payload TEXT NOT NULL, sha256 TEXT NOT NULL, image BLOB);
            CREATE TABLE events (ordinal INTEGER PRIMARY KEY, kind TEXT NOT NULL,
                acquisition REAL NOT NULL, payload TEXT NOT NULL);
        ''')
        self._info('format_version', FORMAT_VERSION)
        self._info('status', 'incomplete')
        self._info('configuration', configuration)
        self._info('calibrations', {k: asdict(v) for k, v in calibrations.items()})
        self._info('metadata', metadata or {})
        self.db.commit()
        self.last = {}
        self.counts = {}
        self.gaps = []
        self.ground_truth_enabled = ground_truth_enabled
        self.truth = (path / "ground_truth.jsonl").open("x", encoding="utf-8") if ground_truth_enabled else None
        self.closed = False

    def _info(self, key, value):
        self.db.execute('INSERT OR REPLACE INTO info VALUES (?, ?)', (key, json.dumps(value, allow_nan=False)))

    def write(self, measurement):
        kind = type(measurement).__name__
        if kind not in TYPES:
            raise TypeError('unsupported measurement')
        meta = measurement.metadata
        previous = self.last.get(meta.sensor_id)
        if previous is None and meta.sequence != 0:
            self.gaps.append([meta.sensor_id, -1, meta.sequence])
        if previous is not None and meta.sequence != previous + 1:
            self.gaps.append([meta.sensor_id, previous, meta.sequence])
        self.last[meta.sensor_id] = meta.sequence
        image = measurement.image if isinstance(measurement, CameraFrame) else None
        payload = to_json(replace(measurement, image=b'') if image is not None else measurement)
        digest = _digest(payload, image)
        self.db.execute('INSERT INTO measurements(sensor,sequence,acquisition,kind,payload,sha256,image) VALUES (?,?,?,?,?,?,?)',
                        (meta.sensor_id, meta.sequence, meta.acquisition_time_s, kind, payload, digest, image))
        # Commit each measurement so a process interruption retains prior samples.
        self.db.commit()
        self.counts[meta.sensor_id] = self.counts.get(meta.sensor_id, 0) + 1

    def event(self, kind, acquisition_time_s, value):
        if kind == 'ground_truth' and not self.ground_truth_enabled:
            raise ValueError('ground truth recording is not enabled')
        if kind == 'ground_truth':
            self.truth.write(json.dumps({'acquisition_time_s': acquisition_time_s, 'value': value}, allow_nan=False) + '\n')
            self.truth.flush()
            return
        if kind not in ('command', 'actuator'):
            raise ValueError('unknown event kind')
        self.db.execute('INSERT INTO events(kind,acquisition,payload) VALUES (?,?,?)',
                        (kind, acquisition_time_s, json.dumps(value, allow_nan=False)))
        self.db.commit()

    def close(self, *, complete=False):
        if self.closed:
            return
        self._info('sequence_discontinuities', self.gaps)
        self._info('measurement_counts', dict(self.db.execute('SELECT sensor, count(*) FROM measurements GROUP BY sensor')))
        self._info('status', 'complete' if complete and not self.gaps else 'incomplete')
        self.db.commit()
        self.db.close()
        if self.truth is not None:
            self.truth.close()
        self.closed = True

    def __enter__(self):
        return self

    def __exit__(self, exc_type, *_):
        self.close()


class ReplaySensorSource:
    """Single-pass replay; make a new iterator to replay again.

    Rows sort by acquisition time, then recorded ordinal, including ties.
    Manual mode yields one item per next(); offline mode has no sleeps.
    """
    def __init__(self, path, *, mode='offline', speed=1.0, sensors=None, start=None, end=None):
        if mode not in ('offline', 'realtime', 'manual') or not math.isfinite(speed) or speed <= 0:
            raise ValueError('invalid replay mode or speed')
        self.path = Path(path) / 'session.sqlite3'
        with sqlite3.connect(f'file:{self.path.resolve()}?mode=ro', uri=True) as db:
            info = {key: json.loads(value) for key, value in db.execute('SELECT key,value FROM info')}
        if info.get('format_version') not in SUPPORTED_VERSIONS:
            raise ValueError('unsupported session format')
        self.version = info['format_version']
        self.calibrations = {key: from_json(CameraCalibration, json.dumps(value))
                             for key, value in info['calibrations'].items()}
        self.mode, self.speed = mode, speed
        self.sensors = set(sensors) if sensors is not None else None
        self.start, self.end = start, end
        self._closed = threading.Event()

    def measurements(self):
        with sqlite3.connect(f'file:{self.path.resolve()}?mode=ro', uri=True) as db:
            first = None
            origin = None
            image_column = 'image' if self.version == 2 else 'NULL'
            for sensor, stamp, kind, payload, image in db.execute(f'SELECT sensor,acquisition,kind,payload,{image_column} FROM measurements ORDER BY acquisition,ordinal'):
                if self._closed.is_set():
                    break
                if self.sensors is not None and sensor not in self.sensors:
                    continue
                if self.start is not None and stamp < self.start or self.end is not None and stamp > self.end:
                    continue
                if self.mode == 'realtime':
                    if first is None:
                        first, origin = stamp, time.monotonic()
                    delay = origin + (stamp - first) / self.speed - time.monotonic()
                    if delay > 0 and self._closed.wait(delay):
                        break
                yield _decode(kind, payload, image, self.version)

    def close(self):
        self._closed.set()


def inspect_session(path):
    with sqlite3.connect(f'file:{(Path(path) / "session.sqlite3").resolve()}?mode=ro', uri=True) as db:
        info = {k: json.loads(v) for k, v in db.execute('SELECT key,value FROM info')}
        info['sensors'] = {row[0]: {'count': row[1], 'first_s': row[2], 'last_s': row[3]}
                           for row in db.execute('SELECT sensor,count(*),min(acquisition),max(acquisition) FROM measurements GROUP BY sensor')}
        return info


def validate_session(path):
    errors = []
    with sqlite3.connect(f'file:{(Path(path) / "session.sqlite3").resolve()}?mode=ro', uri=True) as db:
        if db.execute('PRAGMA integrity_check').fetchone()[0] != 'ok':
            errors.append('SQLite integrity check failed')
        info = {k: json.loads(v) for k, v in db.execute('SELECT key,value FROM info')}
        version = info.get('format_version')
        if version not in SUPPORTED_VERSIONS:
            errors.append('unsupported format version')
            return errors
        if info.get('status') != 'complete':
            errors.append('session is incomplete')
        barrier = info.get('completion_barrier')
        if barrier is not None:
            expected = {key: value for key, value in barrier['expected'].items() if value}
            if expected != dict(db.execute('SELECT sensor,count(*) FROM measurements GROUP BY sensor')):
                errors.append('measurements do not match completion barrier')
            if barrier.get('session_id') != info.get('metadata', {}).get('session_id'):
                errors.append('completion barrier session mismatch')
        actual_counts = dict(db.execute('SELECT sensor,count(*) FROM measurements GROUP BY sensor'))
        if info.get('measurement_counts') is not None and actual_counts != info['measurement_counts']:
            errors.append('measurement counts differ from completion snapshot')
        last = {}
        image_column = 'image' if version == 2 else 'NULL'
        for ordinal, sensor, sequence, stamp, kind, payload, digest, image in db.execute(f'SELECT ordinal,sensor,sequence,acquisition,kind,payload,sha256,{image_column} FROM measurements ORDER BY ordinal'):
            try:
                if _digest(payload, image) != digest:
                    raise ValueError('checksum mismatch')
                sample = _decode(kind, payload, image, version)
                if (sample.metadata.sensor_id, sample.metadata.sequence, sample.metadata.acquisition_time_s) != (sensor, sequence, stamp):
                    raise ValueError('index differs from payload')
                if barrier is not None and sample.metadata.session_id != barrier['session_id']:
                    raise ValueError('measurement session differs from barrier')
                if isinstance(sample, CameraFrame):
                    calibration = info.get('calibrations', {}).get(sample.camera_id)
                    if calibration is None or sample.calibration_id != calibration.get('calibration_id'):
                        raise ValueError('missing or inconsistent camera calibration')
                previous = last.get(sensor)
                last[sensor] = sequence
                if previous is None and sequence != 0 and barrier is not None:
                    raise ValueError('initial sequence is missing')
                if previous is not None and sequence != previous + 1:
                    raise ValueError('sequence discontinuity')
            except (ValueError, KeyError, TypeError) as exc:
                errors.append(f'row {ordinal}: {exc}')
    return errors

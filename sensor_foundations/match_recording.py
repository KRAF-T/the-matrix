"""Owner-scoped offline match recordings, independent of the legacy format.

This module does not connect to Godot or provide a live completion barrier.
A caller must supply counts captured by a trustworthy supervisor. Without them
(or when any loss is observed) the recording is explicitly incomplete.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
import hashlib
import json
from pathlib import Path
import sqlite3
import threading

from .contracts import CameraCalibration, CameraFrame, from_json, to_json
from .recording import TYPES

FORMAT = 'matrix-match-recording-v2'
SUPPORTED_FORMATS = frozenset(('matrix-match-recording-v1', FORMAT))
EVENT_KINDS = frozenset(('command', 'actuator', 'lifecycle'))


def _json(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def _checksum(identity, payload, image=None):
    digest = hashlib.sha256(_json(identity).encode('utf-8'))
    digest.update(b'\0')
    digest.update(payload.encode('utf-8'))
    if image is not None:
        digest.update(b'\0')
        digest.update(image)
    return digest.hexdigest()


def _validate_sources(sources):
    if not isinstance(sources, dict) or not sources or any(
            not isinstance(owner, str) or not owner or not isinstance(session, str) or not session
            for owner, session in sources.items()):
        raise ValueError('owner to source-session mapping must contain nonempty strings')


def _pairs(counts):
    """Encode (owner, sensor) keys as unambiguous rows for JSON metadata."""
    return [{'owner': owner, 'sensor': sensor, 'count': count}
            for (owner, sensor), count in sorted(counts.items())]


def _unpairs(rows):
    result = {}
    for row in rows:
        key = (row['owner'], row['sensor'])
        if key in result or not all(isinstance(x, str) and x for x in key):
            raise ValueError('invalid or duplicate sensor identity')
        count = row['count']
        if isinstance(count, bool) or not isinstance(count, int) or count < 0:
            raise ValueError('invalid measurement count')
        if count:
            result[key] = count
    return result


@dataclass(frozen=True)
class MatchObservation:
    match_session_id: str
    owner: str
    measurement: object


class MatchSessionRecorder:
    """Synchronous, bounded-memory writer for several owner-scoped sources.

    ``source_sessions`` binds each owner to its existing wire-session ID; it
    permits the present yellow/blue wire IDs to coexist under one match ID.
    Separate processes must feed one writer through an external multiplexer.
    """
    def __init__(self, path, *, match_session_id, source_sessions, configuration, calibrations):
        if not isinstance(match_session_id, str) or not match_session_id:
            raise ValueError('match session ID is required')
        _validate_sources(source_sessions)
        self.match_session_id = match_session_id
        self.source_sessions = dict(source_sessions)
        self.calibrations = {owner: dict(cameras) for owner, cameras in calibrations.items()}
        if set(self.calibrations) - set(source_sessions):
            raise ValueError('calibration owner has no source')
        path = Path(path)
        path.mkdir(parents=True, exist_ok=False)
        self.db = sqlite3.connect(path / 'match.sqlite3', check_same_thread=False)
        self.db.executescript('''
            CREATE TABLE info (key TEXT PRIMARY KEY, value TEXT NOT NULL);
            CREATE TABLE measurements (ordinal INTEGER PRIMARY KEY, owner TEXT NOT NULL,
                sensor TEXT NOT NULL, sequence INTEGER NOT NULL, acquisition REAL NOT NULL,
                kind TEXT NOT NULL, payload TEXT NOT NULL, image BLOB, sha256 TEXT NOT NULL,
                UNIQUE(owner, sensor, sequence));
            CREATE TABLE events (ordinal INTEGER PRIMARY KEY, owner TEXT NOT NULL,
                kind TEXT NOT NULL, acquisition REAL NOT NULL, payload TEXT NOT NULL,
                sha256 TEXT NOT NULL);
        ''')
        self._info('format', FORMAT)
        self._info('match_session_id', match_session_id)
        self._info('source_sessions', source_sessions)
        calibration_data = {owner: {sensor: asdict(cal) for sensor, cal in values.items()}
                            for owner, values in self.calibrations.items()}
        self._info('configuration', configuration)
        self._info('calibrations', calibration_data)
        self._info('configuration_sha256', _checksum(
            [FORMAT, match_session_id], _json({'sources': source_sessions, 'configuration': configuration,
                                               'calibrations': calibration_data})))
        self._info('status', 'incomplete')
        self.db.commit()
        self.lock = threading.RLock()
        self.counts = {}
        self.event_counts = {}
        self.last = {}
        self.gaps = []
        self.closed = False

    def _info(self, key, value):
        self.db.execute('INSERT OR REPLACE INTO info VALUES (?, ?)', (key, _json(value)))

    def write(self, owner, measurement):
        with self.lock:
            if self.closed:
                raise RuntimeError('recording is closed')
            kind = type(measurement).__name__
            if kind not in TYPES:
                raise TypeError('unsupported measurement')
            meta = measurement.metadata
            if owner not in self.source_sessions or meta.session_id != self.source_sessions[owner]:
                raise ValueError('measurement source session does not match owner')
            if meta.match_session_id and (meta.match_session_id != self.match_session_id or meta.owner_id != owner):
                raise ValueError('measurement match or owner identity mismatch')
            if isinstance(measurement, CameraFrame):
                cal = self.calibrations.get(owner, {}).get(measurement.camera_id)
                if (meta.sensor_id != measurement.camera_id or not isinstance(cal, CameraCalibration)
                        or measurement.calibration_id != cal.calibration_id
                        or (measurement.width, measurement.height) != (cal.width, cal.height)):
                    raise ValueError('camera identity or calibration mismatch')
            key = (owner, meta.sensor_id)
            previous = self.last.get(key, -1)
            if meta.sequence <= previous:
                raise ValueError('duplicate or out-of-order measurement')
            image = measurement.image if isinstance(measurement, CameraFrame) else None
            payload = to_json(replace(measurement, image=b'') if image is not None else measurement)
            identity = [self.match_session_id, owner, meta.sensor_id, meta.sequence,
                        meta.acquisition_time_s, kind]
            self.db.execute('INSERT INTO measurements(owner,sensor,sequence,acquisition,kind,payload,image,sha256) VALUES (?,?,?,?,?,?,?,?)',
                            (owner, meta.sensor_id, meta.sequence, meta.acquisition_time_s, kind,
                             payload, image, _checksum(identity, payload, image)))
            self.db.commit()
            if meta.sequence != previous + 1:
                self.gaps.append([owner, meta.sensor_id, previous, meta.sequence])
            self.last[key] = meta.sequence
            self.counts[key] = self.counts.get(key, 0) + 1

    def event(self, owner, kind, acquisition_time_s, value):
        with self.lock:
            if self.closed:
                raise RuntimeError('recording is closed')
            if owner not in self.source_sessions and owner != 'match':
                raise ValueError('unknown event owner')
            if kind not in EVENT_KINDS or (kind == 'lifecycle' and owner != 'match'):
                raise ValueError('invalid event kind or owner')
            payload = _json(value)
            identity = [self.match_session_id, owner, kind, acquisition_time_s]
            self.db.execute('INSERT INTO events(owner,kind,acquisition,payload,sha256) VALUES (?,?,?,?,?)',
                            (owner, kind, acquisition_time_s, payload, _checksum(identity, payload)))
            self.db.commit()
            key = (owner, kind)
            self.event_counts[key] = self.event_counts.get(key, 0) + 1

    def close(self, *, expected=None, expected_events=None, barrier_match_session_id=None, source_dropped=0):
        """Close; completion requires external counts and a matching session ID.

        ``expected`` maps (owner, sensor) pairs to scheduled counts;
        ``expected_events`` maps (owner, event kind) pairs to source counts.
        Both must come from a trusted supervisor, not from this recorder.
        """
        with self.lock:
            if self.closed:
                return self.complete
            if isinstance(source_dropped, bool) or not isinstance(source_dropped, int) or source_dropped < 0:
                raise ValueError('source_dropped must be a nonnegative integer')
            normalized = None
            if expected is not None:
                normalized = _unpairs(_pairs(expected))
                if any(owner not in self.source_sessions for owner, _ in normalized):
                    raise ValueError('barrier contains unknown owner')
            normalized_events = None
            if expected_events is not None:
                normalized_events = _unpairs(_pairs(expected_events))
                if any((owner not in self.source_sessions and owner != 'match') or kind not in EVENT_KINDS
                       or (kind == 'lifecycle' and owner != 'match')
                       for owner, kind in normalized_events):
                    raise ValueError('barrier contains invalid event identity')
            self.complete = (normalized is not None and normalized_events is not None
                             and barrier_match_session_id == self.match_session_id
                             and normalized == self.counts and normalized_events == self.event_counts
                             and not self.gaps and source_dropped == 0)
            self._info('measurement_counts', _pairs(self.counts))
            self._info('event_counts', _pairs(self.event_counts))
            self._info('sequence_discontinuities', self.gaps)
            self._info('source_dropped', source_dropped)
            self._info('barrier', None if normalized is None else {
                'match_session_id': barrier_match_session_id, 'expected': _pairs(normalized),
                'expected_events': None if normalized_events is None else _pairs(normalized_events)})
            self._info('status', 'complete' if self.complete else 'incomplete')
            self.db.commit()
            self.db.close()
            self.closed = True
            return self.complete

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class MatchReplaySource:
    """Replay selected owners/sensors, yielding owner and the original contract."""
    def __init__(self, path, *, owners=None, sensors=None):
        self.path = Path(path) / 'match.sqlite3'
        self.owners = None if owners is None else frozenset(owners)
        self.sensors = None if sensors is None else frozenset(sensors)
        self.closed = False
        with sqlite3.connect(f'file:{self.path.resolve()}?mode=ro', uri=True) as db:
            info = {key: json.loads(value) for key, value in db.execute('SELECT key,value FROM info')}
        if info.get('format') not in SUPPORTED_FORMATS:
            raise ValueError('unsupported match recording format')
        self.match_session_id = info['match_session_id']
        _validate_sources(info['source_sessions'])
        config_payload = _json({'sources': info['source_sessions'], 'configuration': info['configuration'],
                                'calibrations': info['calibrations']})
        if _checksum([info['format'], self.match_session_id], config_payload) != info.get('configuration_sha256'):
            raise ValueError('configuration or calibration checksum mismatch')
        self.calibrations_by_owner = {
            owner: {sensor: from_json(CameraCalibration, _json(value)) for sensor, value in cameras.items()}
            for owner, cameras in info['calibrations'].items()}
        self.calibrations = (self.calibrations_by_owner.get(next(iter(self.owners)), {})
                             if self.owners is not None and len(self.owners) == 1 else {})

    def measurements(self):
        """Use existing perception code with an explicitly selected owner."""
        if self.owners is None or len(self.owners) != 1:
            raise ValueError('select exactly one owner for perception replay')
        for observation in self.observations():
            yield observation.measurement

    def events(self):
        with sqlite3.connect(f'file:{self.path.resolve()}?mode=ro', uri=True) as db:
            for owner, kind, acquisition, payload, digest in db.execute(
                    'SELECT owner,kind,acquisition,payload,sha256 FROM events ORDER BY acquisition,ordinal'):
                if self.closed:
                    return
                if self.owners is None or owner in self.owners or owner == 'match':
                    if _checksum([self.match_session_id, owner, kind, acquisition], payload) != digest:
                        raise ValueError('event checksum mismatch')
                    yield {'owner': owner, 'kind': kind, 'acquisition_time_s': acquisition,
                           'value': json.loads(payload)}

    def observations(self):
        with sqlite3.connect(f'file:{self.path.resolve()}?mode=ro', uri=True) as db:
            info = {key: json.loads(value) for key, value in db.execute('SELECT key,value FROM info')}
            if info.get('format') not in SUPPORTED_FORMATS:
                raise ValueError('unsupported match recording format')
            for owner, sensor, sequence, stamp, kind, payload, image, digest in db.execute(
                    'SELECT owner,sensor,sequence,acquisition,kind,payload,image,sha256 FROM measurements ORDER BY acquisition,ordinal'):
                if self.closed:
                    return
                if self.owners is not None and owner not in self.owners:
                    continue
                if self.sensors is not None and sensor not in self.sensors:
                    continue
                identity = [info['match_session_id'], owner, sensor, sequence, stamp, kind]
                if _checksum(identity, payload, image) != digest:
                    raise ValueError('measurement checksum mismatch')
                if kind not in TYPES:
                    raise ValueError('unknown measurement type')
                sample = from_json(TYPES[kind], payload)
                meta = sample.metadata
                if ((meta.sensor_id, meta.sequence, meta.acquisition_time_s) != (sensor, sequence, stamp)
                        or owner not in info['source_sessions'] or meta.session_id != info['source_sessions'][owner]
                        or (meta.match_session_id and (meta.match_session_id != info['match_session_id'] or meta.owner_id != owner))):
                    raise ValueError('measurement identity mismatch')
                if isinstance(sample, CameraFrame):
                    cal = self.calibrations_by_owner.get(owner, {}).get(sample.camera_id)
                    if (image is None or sample.image or meta.sensor_id != sample.camera_id or cal is None
                            or sample.calibration_id != cal.calibration_id
                            or (sample.width, sample.height) != (cal.width, cal.height)):
                        raise ValueError('camera identity or calibration mismatch')
                    sample = replace(sample, image=image)
                elif image is not None:
                    raise ValueError('unexpected image payload')
                yield MatchObservation(info['match_session_id'], owner, sample)

    def close(self):
        self.closed = True


def validate_match_recording(path):
    """Return integrity errors; completeness only attests supplied barrier counts."""
    errors = []
    try:
        with sqlite3.connect(f'file:{(Path(path) / "match.sqlite3").resolve()}?mode=ro', uri=True) as db:
            if db.execute('PRAGMA integrity_check').fetchone()[0] != 'ok':
                errors.append('SQLite integrity check failed')
            info = {key: json.loads(value) for key, value in db.execute('SELECT key,value FROM info')}
            if info.get('format') not in SUPPORTED_FORMATS:
                return errors + ['unsupported match recording format']
            session = info['match_session_id']
            if not isinstance(session, str) or not session:
                return errors + ['invalid match session ID']
            sources = info['source_sessions']
            _validate_sources(sources)
            config_payload = _json({'sources': sources, 'configuration': info['configuration'],
                                    'calibrations': info['calibrations']})
            if _checksum([info['format'], session], config_payload) != info.get('configuration_sha256'):
                errors.append('configuration or calibration checksum mismatch')
            if info.get('status') != 'complete':
                errors.append('recording is incomplete')
            actual = {}
            last = {}
            for ordinal, owner, sensor, sequence, stamp, kind, payload, image, digest in db.execute(
                    'SELECT ordinal,owner,sensor,sequence,acquisition,kind,payload,image,sha256 FROM measurements ORDER BY ordinal'):
                try:
                    identity = [session, owner, sensor, sequence, stamp, kind]
                    if _checksum(identity, payload, image) != digest:
                        raise ValueError('checksum mismatch')
                    if kind not in TYPES:
                        raise ValueError('unknown measurement type')
                    sample = from_json(TYPES[kind], payload)
                    meta = sample.metadata
                    if (meta.sensor_id, meta.sequence, meta.acquisition_time_s) != (sensor, sequence, stamp):
                        raise ValueError('index differs from payload')
                    if owner not in sources or meta.session_id != sources[owner]:
                        raise ValueError('source session does not match owner')
                    if meta.match_session_id and (meta.match_session_id != session or meta.owner_id != owner):
                        raise ValueError('measurement match or owner identity mismatch')
                    if isinstance(sample, CameraFrame):
                        cal = info.get('calibrations', {}).get(owner, {}).get(sample.camera_id)
                        if (image is None or sample.image or meta.sensor_id != sample.camera_id
                                or cal is None or sample.calibration_id != cal.get('calibration_id')
                                or (sample.width, sample.height) != (cal.get('width'), cal.get('height'))):
                            raise ValueError('camera identity or calibration mismatch')
                    elif image is not None:
                        raise ValueError('unexpected image payload')
                    key = (owner, sensor)
                    if sequence != last.get(key, -1) + 1:
                        raise ValueError('sequence discontinuity')
                except (ValueError, KeyError, TypeError) as exc:
                    errors.append(f'measurement {ordinal}: {exc}')
                # Update even on a bad row so one gap does not cascade.
                key = (owner, sensor)
                last[key] = sequence
                actual[key] = actual.get(key, 0) + 1
            actual_events = {}
            for ordinal, owner, kind, stamp, payload, digest in db.execute(
                    'SELECT ordinal,owner,kind,acquisition,payload,sha256 FROM events ORDER BY ordinal'):
                if (owner not in sources and owner != 'match') or kind not in EVENT_KINDS or (kind == 'lifecycle' and owner != 'match'):
                    errors.append(f'event {ordinal}: invalid owner or kind')
                elif _checksum([session, owner, kind, stamp], payload) != digest:
                    errors.append(f'event {ordinal}: checksum mismatch')
                key = (owner, kind)
                actual_events[key] = actual_events.get(key, 0) + 1
            if info.get('event_counts') is not None and actual_events != _unpairs(info['event_counts']):
                errors.append('event counts differ from completion snapshot')
            if actual != _unpairs(info.get('measurement_counts', [])):
                errors.append('measurement counts differ from completion snapshot')
            barrier = info.get('barrier')
            if barrier is None or barrier.get('match_session_id') != session or _unpairs(barrier['expected']) != actual:
                errors.append('measurements do not match external completion barrier')
            if info.get('format') == FORMAT and barrier is not None and (barrier.get('expected_events') is None or
                                        _unpairs(barrier['expected_events']) != actual_events):
                errors.append('events do not match external completion barrier')
            if info.get('source_dropped') != 0:
                errors.append('source reported dropped measurements')
            if info.get('sequence_discontinuities'):
                errors.append('recorded sequence discontinuities')
    except (sqlite3.Error, ValueError, KeyError, TypeError, json.JSONDecodeError) as exc:
        errors.append(f'invalid match recording: {exc}')
    return errors

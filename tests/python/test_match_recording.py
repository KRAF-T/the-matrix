import sqlite3
import tempfile
import threading
import unittest
from pathlib import Path

from sensor_foundations.contracts import CameraCalibration, CameraFrame, ImuSample, Metadata
from sensor_foundations.match_recording import MatchReplaySource, MatchSessionRecorder, validate_match_recording


def calibration(identifier):
    return CameraCalibration(identifier, 1, 1, ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.)),
                             'none', (), 'world', ((1., 0., 0., 0.), (0., 1., 0., 0.),
                                                  (0., 0., 1., 0.), (0., 0., 0., 1.)))


def imu(session, sequence):
    return ImuSample(Metadata('imu', sequence, float(sequence), 'imu', session_id=session),
                     (0., 0., 0.), (0., 0., 9.8))


class MatchRecordingTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name) / 'recording'
        self.sources = {'yellow': 'wire-y', 'blue': 'wire-b', 'shared': 'wire-s'}
        self.cals = {'yellow': {'robot': calibration('yellow-cal')},
                     'blue': {'robot': calibration('blue-cal')},
                     'shared': {'central': calibration('central-cal')}}

    def writer(self):
        return MatchSessionRecorder(self.path, match_session_id='match-1', source_sessions=self.sources,
                                    configuration={'duration': 100}, calibrations=self.cals)

    def test_owner_scoped_roundtrip_and_selection(self):
        writer = self.writer()
        cameras = []
        for owner, session, name, cal in [('yellow', 'wire-y', 'robot', 'yellow-cal'),
                                          ('blue', 'wire-b', 'robot', 'blue-cal'),
                                          ('shared', 'wire-s', 'central', 'central-cal')]:
            sample = CameraFrame(Metadata(name, 0, 0., 'optical', session_id=session), name,
                                 'jpeg', 1, 1, cal, b'\xff\xd8image\xff\xd9')
            cameras.append(sample)
            writer.write(owner, sample)
        for sequence in range(3):
            for owner, session in [('yellow', 'wire-y'), ('blue', 'wire-b')]:
                writer.write(owner, imu(session, sequence))
        writer.event('match', 'lifecycle', 0., {'state': 'started'})
        writer.event('yellow', 'command', 1., {'forward': .2})
        self.assertTrue(writer.close(expected={('yellow', 'robot'): 1, ('blue', 'robot'): 1,
                                               ('shared', 'central'): 1, ('yellow', 'imu'): 3,
                                               ('blue', 'imu'): 3}, expected_events={('match', 'lifecycle'): 1, ('yellow', 'command'): 1}, barrier_match_session_id='match-1'))
        self.assertEqual(validate_match_recording(self.path), [])
        observations = list(MatchReplaySource(self.path).observations())
        self.assertEqual(len(observations), 9)
        self.assertEqual({item.owner for item in observations}, {'yellow', 'blue', 'shared'})
        blue = list(MatchReplaySource(self.path, owners=['blue'], sensors=['robot']).observations())
        self.assertEqual([item.measurement for item in blue], [cameras[1]])
        self.assertEqual(blue[0].match_session_id, 'match-1')
        source = MatchReplaySource(self.path, owners=['blue'])
        self.assertEqual(source.calibrations['robot'].calibration_id, 'blue-cal')
        self.assertEqual(len(list(source.measurements())), 4)
        self.assertEqual([event['kind'] for event in source.events()], ['lifecycle'])
        with self.assertRaises(ValueError):
            list(MatchReplaySource(self.path).measurements())

    def test_missing_source_gap_or_barrier_keeps_session_incomplete(self):
        writer = self.writer()
        writer.write('yellow', imu('wire-y', 0))
        writer.write('blue', imu('wire-b', 1))
        self.assertFalse(writer.close(expected={('yellow', 'imu'): 1, ('blue', 'imu'): 2},
                                      barrier_match_session_id='match-1'))
        errors = validate_match_recording(self.path)
        self.assertIn('recording is incomplete', errors)
        self.assertTrue(any('sequence discontinuity' in e for e in errors))
        self.assertIn('measurements do not match external completion barrier', errors)

    def test_rejects_wrong_owner_duplicate_and_truth(self):
        writer = self.writer()
        with self.assertRaises(ValueError):
            writer.write('yellow', imu('wire-b', 0))
        writer.write('yellow', imu('wire-y', 0))
        with self.assertRaises(ValueError):
            writer.write('yellow', imu('wire-y', 0))
        bad = ImuSample(Metadata('imu', 1, 1., 'imu', session_id='wire-y',
                                 match_session_id='match-1', owner_id='blue'), (0., 0., 0.), (0., 0., 1.))
        with self.assertRaisesRegex(ValueError, 'identity mismatch'):
            writer.write('yellow', bad)
        with self.assertRaises(ValueError):
            writer.event('yellow', 'ground_truth', 0, {})
        self.assertFalse(writer.close())
        self.assertIn('recording is incomplete', validate_match_recording(self.path))

    def test_corrupted_identity_payload_and_event_are_detected(self):
        writer = self.writer()
        writer.write('yellow', imu('wire-y', 0))
        writer.event('yellow', 'command', 0, {'forward': .5})
        writer.close(expected={('yellow', 'imu'): 1}, expected_events=dict(writer.event_counts), barrier_match_session_id='match-1')
        with sqlite3.connect(self.path / 'match.sqlite3') as db:
            db.execute("UPDATE measurements SET owner='blue'")
            db.execute("UPDATE events SET payload='{}'")
        errors = validate_match_recording(self.path)
        self.assertTrue(any('measurement 1: checksum mismatch' in e for e in errors))
        self.assertTrue(any('event 1: checksum mismatch' in e for e in errors))
        with self.assertRaisesRegex(ValueError, 'measurement checksum'):
            list(MatchReplaySource(self.path).observations())
        with self.assertRaisesRegex(ValueError, 'event checksum'):
            list(MatchReplaySource(self.path).events())

    def test_configuration_corruption_is_detected_before_replay(self):
        writer = self.writer()
        writer.write('yellow', imu('wire-y', 0))
        writer.close(expected={('yellow', 'imu'): 1}, expected_events=dict(writer.event_counts), barrier_match_session_id='match-1')
        with sqlite3.connect(self.path / 'match.sqlite3') as db:
            db.execute("UPDATE info SET value='{}' WHERE key='calibrations'")
        self.assertIn('configuration or calibration checksum mismatch', validate_match_recording(self.path))
        with self.assertRaisesRegex(ValueError, 'configuration or calibration checksum mismatch'):
            MatchReplaySource(self.path)

    def test_version_one_recording_remains_readable(self):
        import json
        from sensor_foundations.match_recording import _checksum, _json
        writer = self.writer()
        writer.write('yellow', imu('wire-y', 0))
        writer.close(expected={('yellow', 'imu'): 1}, expected_events={}, barrier_match_session_id='match-1')
        with sqlite3.connect(self.path / 'match.sqlite3') as db:
            info = {key: json.loads(value) for key, value in db.execute('SELECT key,value FROM info')}
            old_format = 'matrix-match-recording-v1'
            payload = _json({'sources': info['source_sessions'], 'configuration': info['configuration'],
                             'calibrations': info['calibrations']})
            db.execute('UPDATE info SET value=? WHERE key=?', (json.dumps(old_format), 'format'))
            db.execute('UPDATE info SET value=? WHERE key=?',
                       (json.dumps(_checksum([old_format, 'match-1'], payload)), 'configuration_sha256'))
            barrier = info['barrier']
            barrier.pop('expected_events')
            db.execute('UPDATE info SET value=? WHERE key=?', (json.dumps(barrier), 'barrier'))
            db.execute("DELETE FROM info WHERE key='event_counts'")
        self.assertEqual(validate_match_recording(self.path), [])
        sample, = MatchReplaySource(self.path, owners=['yellow']).measurements()
        self.assertEqual(sample.metadata.sensor_id, 'imu')

    def test_missing_event_counts_or_trailing_event_cannot_be_complete(self):
        writer = self.writer()
        writer.write('yellow', imu('wire-y', 0))
        writer.event('yellow', 'command', 0., {'forward': .5})
        self.assertFalse(writer.close(expected={('yellow', 'imu'): 1}, barrier_match_session_id='match-1'))
        self.assertIn('events do not match external completion barrier', validate_match_recording(self.path))
        second = Path(self.tmp.name) / 'complete'
        writer = MatchSessionRecorder(second, match_session_id='match-1', source_sessions=self.sources,
                                      configuration={}, calibrations={})
        writer.write('yellow', imu('wire-y', 0))
        writer.event('yellow', 'command', 0., {'forward': .5})
        self.assertTrue(writer.close(expected={('yellow', 'imu'): 1}, expected_events={('yellow', 'command'): 1},
                                     barrier_match_session_id='match-1'))
        with sqlite3.connect(second / 'match.sqlite3') as db:
            db.execute('DELETE FROM events')
        errors = validate_match_recording(second)
        self.assertIn('event counts differ from completion snapshot', errors)
        self.assertIn('events do not match external completion barrier', errors)

    def test_concurrent_sources_are_serialized(self):
        writer = self.writer()
        def write_side(owner, session):
            for seq in range(30):
                writer.write(owner, imu(session, seq))
        threads = [threading.Thread(target=write_side, args=(o, s)) for o, s in [('yellow', 'wire-y'), ('blue', 'wire-b')]]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        self.assertTrue(writer.close(expected={('yellow', 'imu'): 30, ('blue', 'imu'): 30}, expected_events={},
                                     barrier_match_session_id='match-1'))
        self.assertEqual(validate_match_recording(self.path), [])

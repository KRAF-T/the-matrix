import tempfile
import unittest
from pathlib import Path

from sensor_foundations.contracts import CameraCalibration, CameraFrame, ImuSample, Metadata
from sensor_foundations.recording import SessionRecorder, ReplaySensorSource, inspect_session, validate_session


class RecordingTests(unittest.TestCase):
    def test_roundtrip_order_filter_repeat_and_bytes(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'session'
            camera = CameraFrame(Metadata('cam', 0, 2.0, 'optical'), 'cam', 'jpeg', 1, 1, 'cal', b'\xff\xd8\xff\x00')
            imu = ImuSample(Metadata('imu', 0, 1.0, 'imu'), (1., 2., 3.), (4., 5., 6.))
            cal = CameraCalibration('cal', 1, 1, ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.)), 'none', (), 'world', ((1., 0., 0., 0.), (0., 1., 0., 0.), (0., 0., 1., 0.), (0., 0., 0., 1.)))
            with SessionRecorder(path, configuration={'imu': True}, calibrations={'cam': cal}) as writer:
                writer.write(camera)
                writer.write(imu)
                writer.close(complete=True)
            self.assertEqual(validate_session(path), [])
            self.assertEqual(inspect_session(path)['sensors']['cam']['count'], 1)
            source = ReplaySensorSource(path)
            self.assertEqual(list(source.measurements()), [imu, camera])
            self.assertEqual(list(source.measurements()), [imu, camera])
            self.assertEqual(list(ReplaySensorSource(path, sensors=['cam'], start=1.5).measurements()), [camera])

    def test_gap_and_interruption_are_incomplete(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'session'
            writer = SessionRecorder(path, configuration={}, calibrations={})
            for seq in (0, 2):
                writer.write(ImuSample(Metadata('imu', seq, float(seq), 'imu'), (0., 0., 0.), (0., 0., 1.)))
            writer.close(complete=True)
            self.assertEqual(inspect_session(path)['status'], 'incomplete')
            self.assertTrue(validate_session(path))
            other = Path(tmp) / 'interrupted'
            writer = SessionRecorder(other, configuration={}, calibrations={})
            writer.close()
            self.assertTrue(validate_session(other))


if __name__ == '__main__':
    unittest.main()

class FreshnessTests(unittest.TestCase):
    def test_stale_and_missing_timestamps_are_counted(self):
        from sensor_foundations.freshness import FreshSensorSource
        class Source:
            def measurements(self):
                for seq, stamp in enumerate((9000000, 1000000, None)):
                    yield ImuSample(Metadata('imu', seq, float(seq), 'imu', acquisition_monotonic_us=stamp), (0., 0., 0.), (0., 0., 1.))
            def close(self):
                pass
        source = FreshSensorSource(Source(), 2.0, now=lambda: 10.0)
        self.assertEqual(len(list(source.measurements())), 1)
        self.assertEqual((source.delivered, source.stale, source.missing_timestamp), (1, 1, 1))

    def test_truth_requires_opt_in_and_is_separate(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'session'
            writer = SessionRecorder(path, configuration={}, calibrations={})
            with self.assertRaises(ValueError):
                writer.event('ground_truth', 1, {'pose': [1, 2]})
            writer.close()
            self.assertFalse((path / 'ground_truth.jsonl').exists())
            path = Path(tmp) / 'truth'
            writer = SessionRecorder(path, configuration={}, calibrations={}, ground_truth_enabled=True)
            writer.event('ground_truth', 1, {'pose': [1, 2]})
            writer.close()
            self.assertTrue((path / 'ground_truth.jsonl').exists())
            self.assertEqual(list(ReplaySensorSource(path).measurements()), [])

class IntegrityTests(unittest.TestCase):
    def test_blob_storage_and_corruption(self):
        import sqlite3
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'session'
            camera = CameraFrame(Metadata('cam', 0, 0., 'optical'), 'cam', 'jpeg', 1, 1, 'cal', b'\xff\xd8data\xff\xd9')
            cal = CameraCalibration('cal', 1, 1, ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.)), 'none', (), 'world', ((1., 0., 0., 0.), (0., 1., 0., 0.), (0., 0., 1., 0.), (0., 0., 0., 1.)))
            with SessionRecorder(path, configuration={}, calibrations={'cam': cal}) as writer:
                writer.write(camera)
                writer.close(complete=True)
            with sqlite3.connect(path / 'session.sqlite3') as db:
                self.assertEqual(db.execute('SELECT image FROM measurements').fetchone()[0], camera.image)
                db.execute('UPDATE measurements SET image=?', (b'changed',))
            self.assertTrue(any('checksum mismatch' in error for error in validate_session(path)))

    def test_version_one_session_remains_readable(self):
        import hashlib
        import json
        import sqlite3
        from sensor_foundations.contracts import to_json
        from sensor_session import compare
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'session'
            sample = CameraFrame(Metadata('cam', 0, 0., 'optical'), 'cam', 'jpeg', 1, 1, 'cal', b'\xff\xd8old\xff\xd9')
            cal = CameraCalibration('cal', 1, 1, ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.)), 'none', (), 'world', ((1., 0., 0., 0.), (0., 1., 0., 0.), (0., 0., 1., 0.), (0., 0., 0., 1.)))
            writer = SessionRecorder(path, configuration={}, calibrations={'cam': cal})
            writer.close(complete=True)
            with sqlite3.connect(path / 'session.sqlite3') as db:
                db.execute('UPDATE info SET value=? WHERE key=?', (json.dumps(1), 'format_version'))
                payload = to_json(sample)
                db.execute('INSERT INTO measurements(sensor,sequence,acquisition,kind,payload,sha256) VALUES (?,?,?,?,?,?)', ('cam', 0, 0., 'CameraFrame', payload, hashlib.sha256(payload.encode()).hexdigest()))
                db.execute('UPDATE info SET value=? WHERE key=?', (json.dumps({'cam': 1}), 'measurement_counts'))
            self.assertEqual(list(ReplaySensorSource(path).measurements()), [sample])
            self.assertEqual(validate_session(path), [])
            other = Path(tmp) / 'v2'
            with SessionRecorder(other, configuration={}, calibrations={'cam': cal}) as writer:
                writer.write(sample)
                writer.close(complete=True)
            self.assertTrue(compare(path, other)['equal_measurements'])

    def test_removed_trailing_row_is_detected(self):
        import sqlite3
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'session'
            writer = SessionRecorder(path, configuration={}, calibrations={})
            for seq in range(2):
                writer.write(ImuSample(Metadata('imu', seq, float(seq), 'imu'), (0., 0., 0.), (0., 0., 1.)))
            writer.close(complete=True)
            with sqlite3.connect(path / 'session.sqlite3') as db:
                db.execute('DELETE FROM measurements WHERE sequence=1')
            self.assertIn('measurement counts differ from completion snapshot', validate_session(path))

class CalibrationTests(unittest.TestCase):
    def test_calibration_roundtrip(self):
        from sensor_foundations.contracts import CameraCalibration
        calibration = CameraCalibration('cal', 640, 360,
            ((1., 0., 2.), (0., 3., 4.), (0., 0., 1.)), 'none', (), 'world',
            ((1., 0., 0., .1), (0., 1., 0., .2), (0., 0., 1., .3), (0., 0., 0., 1.)))
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'session'
            writer = SessionRecorder(path, configuration={}, calibrations={'cam': calibration})
            writer.close(complete=True)
            self.assertEqual(ReplaySensorSource(path).calibrations['cam'], calibration)

class BarrierTests(unittest.TestCase):
    def test_loss_accounting_and_disabled_sensors(self):
        from sensor_foundations.recording import reconcile_barrier
        barrier = {'session_id': 's', 'expected': {'imu': 3, 'disabled_camera': 0}}
        self.assertTrue(reconcile_barrier(barrier, 's', {'imu': 3}, [], 0)[0])
        ok, report = reconcile_barrier(barrier, 's', {'imu': 2}, [['imu', -1, 1]], 0)
        self.assertFalse(ok)
        self.assertEqual(report['count_difference'], {'imu': 1})
        self.assertFalse(reconcile_barrier(barrier, 's', {'imu': 3}, [], 1)[0])
        self.assertFalse(reconcile_barrier(barrier, 'other', {'imu': 3}, [], 0)[0])

    def test_missing_initial_measurement_is_a_gap(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = SessionRecorder(Path(tmp) / 'session', configuration={}, calibrations={})
            writer.write(ImuSample(Metadata('imu', 3, 1., 'imu'), (0., 0., 0.), (0., 0., 1.)))
            writer.close(complete=True)
            self.assertEqual(inspect_session(Path(tmp) / 'session')['status'], 'incomplete')

class DiscontinuityReportingTests(unittest.TestCase):
    def test_gap_is_reported_once_and_next_gap_is_independent(self):
        import tempfile
        from pathlib import Path
        from sensor_foundations.contracts import ImuSample, Metadata
        from sensor_foundations.recording import SessionRecorder, validate_session
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'session'
            writer = SessionRecorder(path, configuration={}, calibrations={})
            for seq in (0, 2, 3, 5, 6):
                writer.write(ImuSample(Metadata('imu', seq, float(seq), 'imu'), (0., 0., 0.), (0., 0., 1.)))
            writer.close()
            errors = validate_session(path)
            self.assertEqual(sum(error.endswith('sequence discontinuity') for error in errors), 2)

    def test_missing_initial_sequence_is_reported_once(self):
        import tempfile
        from pathlib import Path
        from sensor_foundations.contracts import ImuSample, Metadata
        from sensor_foundations.recording import SessionRecorder, validate_session
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'session'
            writer = SessionRecorder(path, configuration={}, calibrations={}, metadata={'session_id': 's'})
            for seq in (3, 4, 5):
                writer.write(ImuSample(Metadata('imu', seq, float(seq), 'imu', session_id='s'), (0., 0., 0.), (0., 0., 1.)))
            writer._info('completion_barrier', {'session_id': 's', 'expected': {'imu': 3}})
            writer.close()
            errors = validate_session(path)
            self.assertEqual(sum(error.endswith('initial sequence is missing') for error in errors), 1)
            self.assertEqual(sum(error.endswith('sequence discontinuity') for error in errors), 0)

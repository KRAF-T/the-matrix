import unittest
from unittest.mock import patch
from camera_stream import Frame
from sensor_foundations.contracts import CameraCalibration, LidarScan
from sensor_foundations.simulation import SimulationSensorSource


class FakeConnection:
    def calibrations(self):
        c = CameraCalibration('c', 640, 360, ((1,0,0),(0,1,0),(0,0,1)), 'none', (), 'world', ((1,0,0,0),(0,1,0,0),(0,0,1,0),(0,0,0,1)))
        return 'session', {'central': c, 'lateral': c, 'robot': c}

    def encoder_samples(self):
        return []


class SourceTest(unittest.TestCase):
    def test_rejects_mismatched_session_and_calibration(self):
        source = SimulationSensorSource(FakeConnection())
        wrong_session = Frame(0, .1, {}, session_id='other')
        with self.assertRaisesRegex(RuntimeError, 'session changed'):
            list(source._decode_frame(wrong_session))
        wrong_calibration = Frame(0, .1, {'robot': b'jpeg'}, session_id='session', calibration_ids={'robot': 'wrong'})
        with self.assertRaisesRegex(ValueError, 'calibration changed'):
            list(source._decode_frame(wrong_calibration))

    def test_rejects_wrong_camera_owner_and_match(self):
        connection = FakeConnection()
        connection.match_session_id = 'match'
        connection.owner_id = 'blue'
        source = SimulationSensorSource(connection)
        camera = {'width': 640, 'height': 360, 'valid': True,
                  'match_session_id': 'match', 'owner_id': 'yellow'}
        frame = Frame(0, .1, {'robot': b'jpeg'}, session_id='session',
                      calibration_ids={'robot': 'c'}, camera_metadata={'robot': camera})
        with self.assertRaisesRegex(ValueError, 'camera identity'):
            list(source._decode_frame(frame))
        camera['owner_id'] = 'blue'
        sample, = source._decode_frame(frame)
        self.assertEqual((sample.metadata.match_session_id, sample.metadata.owner_id), ('match', 'blue'))
        camera['match_session_id'] = 'other'
        with self.assertRaisesRegex(ValueError, 'camera identity'):
            list(source._decode_frame(frame))

    def test_shared_camera_requires_explicit_configuration(self):
        connection = FakeConnection()
        connection.match_session_id = 'match'
        connection.owner_id = 'blue'
        connection.configuration = {'simulation': {'central_camera_owner': 'both'}}
        source = SimulationSensorSource(connection)
        camera = {'width': 640, 'height': 360, 'valid': True,
                  'match_session_id': 'match', 'owner_id': 'shared'}
        frame = Frame(0, .1, {'central': b'jpeg'}, session_id='session',
                      calibration_ids={'central': 'c'}, camera_metadata={'central': camera})
        sample, = source._decode_frame(frame)
        self.assertEqual(sample.metadata.owner_id, 'shared')
        connection.configuration['simulation']['central_camera_owner'] = 'blue'
        with self.assertRaisesRegex(ValueError, 'camera identity'):
            list(source._decode_frame(frame))

    def test_embedded_legacy_lidar_not_redelivered(self):
        images = {name: b'jpeg' for name in ('central', 'lateral', 'robot')}
        frames = [Frame(0, .1, images, (1., 0.), .1), Frame(1, .133, images, (1., 0.), .1)]
        source = SimulationSensorSource(FakeConnection())
        samples = [sample for frame in frames for sample in source._decode_frame(frame)]
        self.assertFalse(any(isinstance(sample, LidarScan) for sample in samples))


if __name__ == '__main__':
    unittest.main()

class LosslessQueueTest(unittest.TestCase):
    def test_full_queue_blocks_and_resumes_without_dropping(self):
        import threading
        import time
        source = SimulationSensorSource(FakeConnection(), lossless=True)
        frames = [Frame(i, float(i), {}) for i in range(10)]
        def fake_frames(*args, **kwargs):
            yield from frames
        with patch('camera_stream.frames', side_effect=fake_frames):
            worker = threading.Thread(target=source._receive)
            worker.start()
            deadline = time.monotonic() + 2
            while source._queue.qsize() < 8 and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertEqual(source._queue.qsize(), 8)
            self.assertEqual(source._queue.get(timeout=1).frame_id, 0)
            self.assertEqual(source._queue.get(timeout=1).frame_id, 1)
            deadline = time.monotonic() + 2
            while source._queue.qsize() < 8 and time.monotonic() < deadline:
                time.sleep(.01)
            source._stop.set()
            worker.join(timeout=2)
            self.assertFalse(worker.is_alive())
            self.assertEqual([source._queue.get_nowait().frame_id for _ in range(8)], list(range(2, 10)))
            self.assertEqual(source.dropped_packets, 0)

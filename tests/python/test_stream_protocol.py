import socket
import json
import struct
import unittest
import threading
from unittest.mock import patch
from camera_stream import frames


class StreamProtocolTest(unittest.TestCase):
    def test_evt5_variable_cameras_and_identity(self):
        client, server = socket.socketpair()
        camera = {'sensor_id': 'overhead', 'payload_size': 3, 'sequence': 4,
                  'session_id': 's1', 'schema_version': 1, 'calibration_id': 'cal1',
                  'acquisition_time_s': 1.0, 'acquisition_monotonic_us': 100, 'frame_id': 'camera_overhead',
                  'encoding': 'jpeg', 'width': 640, 'height': 360, 'valid': True}
        envelope = {'schema_version': 1, 'session_id': 's1', 'sequence': 2,
                    'acquisition_time_s': 1.0, 'acquisition_monotonic_us': 100,
                    'cameras': [camera], 'lidar': {'distances': [1.0], 'time_s': .9, 'monotonic_us': 90}}
        raw = json.dumps(envelope).encode()
        try:
            server.sendall(b'EVT5' + struct.pack('<I', len(raw)) + raw + b'jpg')
            server.shutdown(socket.SHUT_WR)
            with patch('camera_stream.socket.create_connection', return_value=client):
                frame, = list(frames())
            self.assertEqual(frame.jpeg, {'overhead': b'jpg'})
            self.assertEqual(frame.calibration_ids, {'overhead': 'cal1'})
            self.assertEqual(frame.session_id, 's1')
            self.assertEqual(frame.camera_sequences, {'overhead': 4})
        finally:
            client.close()
            server.close()

    def test_evt5_accepts_large_camera_payload(self):
        client, server = socket.socketpair()
        size = 4_000_001
        camera = {'sensor_id': 'central', 'payload_size': size, 'sequence': 0,
                  'session_id': 's', 'schema_version': 1, 'calibration_id': 'cal',
                  'acquisition_time_s': 1.0, 'acquisition_monotonic_us': 1,
                  'frame_id': 'camera_central', 'encoding': 'jpeg', 'width': 4624, 'height': 3472}
        envelope = {'schema_version': 1, 'session_id': 's', 'sequence': 0,
                    'acquisition_time_s': 1.0, 'acquisition_monotonic_us': 1,
                    'cameras': [camera], 'lidar': {'distances': [], 'time_s': 1, 'monotonic_us': 1}}
        raw = json.dumps(envelope).encode()
        def write():
            with server:
                server.sendall(b'EVT5' + struct.pack('<I', len(raw)) + raw + b'x' * size)
        worker = threading.Thread(target=write)
        worker.start()
        try:
            with patch('camera_stream.socket.create_connection', return_value=client):
                frame, = list(frames())
            self.assertEqual(len(frame.jpeg['central']), size)
            self.assertEqual(frame.camera_metadata['central']['width'], 4624)
        finally:
            client.close()
            worker.join()

    def test_evt4_sparse_images_and_sequences(self):
        client, server = socket.socketpair()
        try:
            packet = struct.pack('<4sQdIII', b'EVT4', 15, 2.5, 3, 0, 2)
            packet += b'abcde'
            packet += struct.pack('<dI', 2.4, 450) + struct.pack('<450f', *([1.] * 450))
            packet += struct.pack('<QQqqq', 123, 120, 10, -1, 21)
            server.sendall(packet)
            server.shutdown(socket.SHUT_WR)
            with patch('camera_stream.socket.create_connection', return_value=client):
                result = list(frames())
            frame, = result
            self.assertEqual(frame.jpeg, {'central': b'abc', 'robot': b'de'})
            self.assertEqual(frame.camera_sequences, {'central': 10, 'lateral': -1, 'robot': 21})
            self.assertEqual((frame.acquisition_monotonic_us, frame.lidar_monotonic_us), (123, 120))
        finally:
            client.close()
            server.close()


if __name__ == '__main__':
    unittest.main()

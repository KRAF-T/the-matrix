import socket
import struct
import unittest
from unittest.mock import patch
from camera_stream import frames


class StreamProtocolTest(unittest.TestCase):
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

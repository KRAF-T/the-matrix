"""Runner must not attach to an old simulator on an occupied port."""
import unittest
from unittest.mock import patch
from autonomy.run import launch_godot, wait_port


class LaunchGuardTest(unittest.TestCase):
    @patch('autonomy.run.subprocess.Popen')
    @patch('autonomy.run.socket.create_connection')
    def test_existing_listener_prevents_spawn(self, connection, popen):
        with self.assertRaisesRegex(RuntimeError, 'already in use'):
            launch_godot('/tmp/config.json', 9766, 9765, '/tmp/unused.log')
        popen.assert_not_called()
        connection.assert_called_once()

    def test_dead_process_is_not_treated_as_ready(self):
        class Exited:
            returncode = 1
            def poll(self):
                return 1
        with self.assertRaisesRegex(RuntimeError, 'exited before opening'):
            wait_port(9766, timeout=1, process=Exited())


if __name__ == '__main__':
    unittest.main()

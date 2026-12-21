import math
import unittest
from unittest.mock import patch

from match_sdk import MatchRobot, team_to_world, world_to_team, team_yaw_to_world, world_yaw_to_team


class FramesTest(unittest.TestCase):
    def test_roundtrip_and_handedness(self):
        for team in ('yellow', 'blue'):
            self.assertEqual(world_to_team(team_to_world((1, 2, 3), team), team), (1, 2, 3))
            self.assertAlmostEqual(world_yaw_to_team(team_yaw_to_world(.7, team), team), .7)
        x = team_to_world((1, 0, 0), 'blue')
        y = team_to_world((0, 1, 0), 'blue')
        self.assertEqual(x[0] * y[1] - x[1] * y[0], 1)
        self.assertAlmostEqual(abs(team_yaw_to_world(0, 'blue')), math.pi)
        with self.assertRaises(ValueError):
            team_to_world((0, 0, 0), 'red')


class ClientTest(unittest.TestCase):
    @patch('match_sdk.client.SimulationSensorSource')
    @patch('match_sdk.client.SimulationConnection')
    def test_commands_and_inventory(self, connection, source):
        connection.return_value.configuration = {'simulation': {'lidar_enabled': False}}
        source.return_value.calibrations = {'robot': object()}
        with MatchRobot('blue') as robot:
            self.assertEqual(robot.inventory(), {'cameras': ('robot',), 'lidar': False, 'imu': True, 'wheel_encoders': True})
            robot.drive(.5, -.2, .1)
            with self.assertRaises(ValueError):
                robot.drive(float('nan'))
            with self.assertRaises(ValueError):
                robot.gripper('invalid')
            robot.ready()
            self.assertEqual(connection.return_value.request.call_args.args[0], 'start')
            identify = connection.return_value.request.call_args_list[0]
            self.assertEqual(identify.args[0], 'identify')
            self.assertEqual(identify.kwargs['language'], 'Python')
        source.return_value.close.assert_called_once()
        connection.return_value.close.assert_called_once()


class ProgramIdentityTest(unittest.TestCase):
    def test_explicit_then_environment_then_empty(self):
        from match_sdk.client import program_identity
        with patch.dict('os.environ', {'MATRIX_PROGRAM_AUTHOR': 'Équipe', 'MATRIX_PROGRAM_VERSION': ''}):
            info = program_identity({'name': 'mon_robot', 'version': '2.1'})
            self.assertEqual(info, {'language': 'Python', 'name': 'mon_robot', 'version': '2.1', 'author': 'Équipe'})
            self.assertEqual(program_identity({'name': 'x'})['version'], '')
        with self.assertRaises(ValueError):
            program_identity({'team': 'yellow'})


class TeamSymmetryTest(unittest.TestCase):
    def test_landmarks_are_rotated_not_mirrored(self):
        from autonomy.field import LIDAR_LANDMARKS, team_landmarks
        self.assertEqual(team_landmarks('yellow'), LIDAR_LANDMARKS)
        for (n, x, y, hx, hy), (m, bx, by, bhx, bhy) in zip(LIDAR_LANDMARKS, team_landmarks('blue')):
            self.assertEqual((n, -x, -y, hx, hy), (m, bx, by, bhx, bhy))

    def test_marker_ids(self):
        from match_sdk.client import TEAM_MARKER_IDS
        self.assertEqual(TEAM_MARKER_IDS, {'yellow': 6, 'blue': 1})

"""Experimental match hardware endpoint preserves team/session isolation."""
import unittest
from types import SimpleNamespace
from match_sdk import MatchRobot


class FakeConnection:
    def __init__(self, response):
        self.response = response
        self.match_session_id = 'match'
    def request(self, action):
        assert action == 'hardware_samples'
        return self.response


def robot(response):
    value = MatchRobot.__new__(MatchRobot)
    value.team = 'yellow'
    value.source = SimpleNamespace(session_id='match-yellow')
    value.connection = FakeConnection(response)
    return value


def response():
    return {'hardware_owner_id': 'yellow', 'hardware_session_id': 'match-yellow',
            'hardware_match_session_id': 'match', 'hardware_samples': [
                {'id': 'front_range', 'team': 'yellow', 'sequence': 0, 'timestamp_s': 1.0,
                 'available_at_s': 1.05, 'frame': 'sensor', 'distance_m': 0.3, 'status': 'valid'}]}


class HardwareMatchApiTest(unittest.TestCase):
    def test_reads_own_sample(self):
        self.assertEqual(robot(response()).experimental_hardware_samples()[0]['distance_m'], 0.3)

    def test_rejects_other_team_or_session(self):
        for key, bad in [('hardware_owner_id', 'blue'), ('hardware_session_id', 'other'),
                         ('hardware_match_session_id', 'other')]:
            result = response()
            result[key] = bad
            with self.assertRaises(ValueError):
                robot(result).experimental_hardware_samples()
        result = response()
        result['hardware_samples'][0]['team'] = 'blue'
        with self.assertRaises(ValueError):
            robot(result).experimental_hardware_samples()


if __name__ == '__main__':
    unittest.main()

import unittest

from validation.check_symmetry import compare


def report(rates, gaps):
    return {'rates_hz': rates, 'sequence_gaps': gaps}


class SymmetryCheckTest(unittest.TestCase):
    def test_equal_teams_pass(self):
        side = report({'robot': 30.1, 'central': 30.1, 'imu': 100.2}, {'robot': 0, 'central': 0, 'imu': 11})
        self.assertEqual(compare(side, dict(side)), [])

    def test_half_rate_for_one_team_is_reported(self):
        yellow = report({'robot': 29.8, 'central': 29.8}, {'robot': 31, 'central': 31})
        blue = report({'robot': 15.0, 'central': 15.0}, {'robot': 1510, 'central': 1510})
        problems = compare(yellow, blue)
        self.assertEqual(len(problems), 4)
        self.assertTrue(any('robot: rate' in p for p in problems))

    def test_sensor_missing_for_one_team_is_reported(self):
        self.assertEqual(compare(report({'central': 10.0}, {}), report({}, {})), ['central: only delivered to one team'])


if __name__ == '__main__':
    unittest.main()

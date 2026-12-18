"""Exercise geometric association with repeated IDs and occluded candidates."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None


@unittest.skipUnless(cv2 is not None, 'requires OpenCV and NumPy')
class MatchCameraEvaluationTest(unittest.TestCase):
    def test_repeated_ids_are_matched_one_to_one_by_geometry(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'validation'))
        from benchmark_match_aruco import evaluate
        from sensor_foundations.contracts import CameraCalibration
        k = ((100., 0., 100.), (0., 100., 100.), (0., 0., 1.))
        transform = ((1., 0., 0., 0.), (0., 1., 0., 0.), (0., 0., 1., 0.), (0., 0., 0., 1.))
        cal = CameraCalibration('cal', 200, 200, k, 'none', (), 'world', transform)
        markers = []
        observations = []
        for x, visible in ((-.3, [True]*4), (.3, [True, True, False, False])):
            points = np.array([[-.04, -.04, 0], [.04, -.04, 0], [.04, .04, 0], [-.04, .04, 0]]) + [x, 0, 1]
            projected = cv2.projectPoints(points, np.zeros(3), np.zeros(3), np.asarray(k), None)[0]
            observations.append(projected.astype(np.float32).reshape(1, 4, 2))
            markers.append({'corners_optical_m': points.tolist(), 'visible_corners': visible,
                            'position_optical_m': [x, 0, 1], 'rotation_optical': np.eye(3).tolist(),
                            'level': 1, 'stone_speed_mps': 0.0})
        with patch('benchmark_match_aruco.detect', return_value=([observations[1], observations[0]], np.array([[13], [13]]), [])):
            result = evaluate(np.zeros((200, 200), np.uint8), {'markers': markers}, cal, None, None)
        self.assertEqual((result['eligible'], result['detected_eligible']), (1, 1))
        self.assertEqual((result['partially_occluded'], result['partially_occluded_matched']), (1, 1))
        self.assertEqual(result['unmatched_id13_detections'], 0)
        self.assertLess(result['corner_rmse_px'][0], .001)


if __name__ == '__main__':
    unittest.main()

"""ArUco detections in calibrated camera parent frames, usable during replay."""
from dataclasses import dataclass
import numpy as np
import cv2


@dataclass(frozen=True)
class Detection:
    camera_id: str
    corners_px: tuple
    position_parent_m: tuple
    normal_parent: tuple
    reprojection_error_px: float
    ambiguous: bool
    position_spread_m: float = float("inf")


def detect(frame, calibration, marker_size_m=.08, ambiguity_ratio=1.2):
    """Detect ID 13; report planar pose ambiguity rather than inventing identity.

    Returned coordinates are in calibration.parent_frame, which may be world or
    robot_base. They are not an absolute robot pose. Multiple detections retain
    no persistent identity. A failed or invalid frame yields no detections.
    """
    if marker_size_m <= 0 or frame.calibration_id != calibration.calibration_id:
        raise ValueError('invalid marker size or mismatched calibration')
    if not frame.metadata.valid:
        return []
    if not hasattr(cv2, 'aruco'):
        raise RuntimeError('OpenCV ArUco support is required')
    image = cv2.imdecode(np.frombuffer(frame.image, np.uint8), cv2.IMREAD_GRAYSCALE)
    if image is None or image.shape != (frame.height, frame.width):
        return []
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        corners, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(image)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(image, dictionary)
    if ids is None:
        return []
    s = marker_size_m / 2
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)
    K = np.asarray(calibration.intrinsic_matrix, dtype=np.float64)
    distortion = np.asarray(calibration.distortion_coefficients, dtype=np.float64)
    transform = np.asarray(calibration.parent_from_optical, dtype=np.float64)
    detections = []
    for corner, marker_id in zip(corners, ids.ravel()):
        if marker_id != 13:
            continue
        points = np.asarray(corner, dtype=np.float64).reshape(4, 2)
        n, rotations, translations, errors = cv2.solvePnPGeneric(obj, points, K, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        choices = sorted(((float(np.asarray(e).item()), r, t) for r, t, e in zip(rotations, translations, errors)
                          if np.asarray(t).ravel()[2] > 0), key=lambda item: item[0])
        if not n or not choices:
            continue
        error, rotation, translation = choices[0]
        normal = cv2.Rodrigues(rotation)[0][:, 2]
        position = transform[:3, :3] @ translation.ravel() + transform[:3, 3]
        parent_normal = transform[:3, :3] @ normal
        ambiguous = len(choices) > 1 and choices[1][0] <= max(error * ambiguity_ratio, error + .1)
        spread = float(np.linalg.norm(choices[1][2].ravel() - translation.ravel())) if ambiguous else 0.0
        detections.append(Detection(frame.camera_id, tuple(map(tuple, points)), tuple(position), tuple(parent_normal), error, ambiguous, spread))
    return detections

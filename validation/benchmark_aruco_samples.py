"""Count ArUco detections in profile sample images; not a ground-truth evaluation."""
import argparse
import json
from pathlib import Path
import resource
import time
import cv2


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--images', type=Path, default=Path(__file__).parent / 'camera-profiles')
    p.add_argument('--repeat', type=int, default=5)
    args = p.parse_args()
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    parameters = (cv2.aruco.DetectorParameters() if hasattr(cv2.aruco, "DetectorParameters")
                  else cv2.aruco.DetectorParameters_create())
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    results = []
    for path in sorted(args.images.glob('*.jpg')):
        image = cv2.imread(str(path))
        if image is None:
            raise ValueError(f'Cannot decode {path}')
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        durations = []
        for _ in range(args.repeat):
            start = time.perf_counter()
            if hasattr(cv2.aruco, "ArucoDetector"):
                corners, ids, rejected = cv2.aruco.ArucoDetector(dictionary, parameters).detectMarkers(gray)
            else:
                corners, ids, rejected = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)
            durations.append(time.perf_counter() - start)
        identifiers = [] if ids is None else ids.flatten().tolist()
        results.append({'profile': path.stem, 'size': [image.shape[1], image.shape[0]],
                        'marker_13_detections': identifiers.count(13),
                        'other_ids': [int(i) for i in identifiers if i != 13],
                        'rejected_candidates': len(rejected),
                        'detection_ms_mean': 1000 * sum(durations) / len(durations),
                        'peak_rss_native_units': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss})
    print(json.dumps({'opencv_version': cv2.__version__, 'repeat': args.repeat, 'samples': results,
                      'limitation': 'No ground truth: recall, false detections and pose/corner error are not measured.'}, indent=2))


if __name__ == '__main__':
    main()

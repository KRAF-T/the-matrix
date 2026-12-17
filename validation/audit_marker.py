"""Check the stone marker bitmap and its provisional physical dimensions."""
from pathlib import Path
import cv2
import numpy as np

image = cv2.imread(str(Path(__file__).resolve().parents[1] / 'assets/tag-pierre.png'), cv2.IMREAD_GRAYSCALE)
if image is None or image.shape != (1280, 1280):
    raise SystemExit('Unexpected marker bitmap dimensions')
if not np.isin(image, (0, 255)).all():
    raise SystemExit('Marker pixels are not binary')
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
if hasattr(cv2.aruco, 'ArucoDetector'):
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(image)
else:
    corners, ids, _ = cv2.aruco.detectMarkers(image, dictionary)
if ids is None or ids.ravel().tolist() != [13]:
    raise SystemExit('Expected exactly one ID 13 marker')
points = corners[0].reshape(4, 2)
if not np.allclose(points, [[160, 160], [1119, 160], [1119, 1119], [160, 1119]], atol=1):
    raise SystemExit('Unexpected marker bounds')
print('ID 13: 1280 px label, 960 px black square, 160 px quiet border; at 106.67 mm label: 80 mm square, 13.33 mm border.')

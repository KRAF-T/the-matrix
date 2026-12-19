"""Camera: wait for one frame of every available camera, decode it and save a JPEG file.

Run: python3 -m examples.sdk_snippets.camera [--out DIR]   (OpenCV is optional: it only prints the decoded shape)
"""
import pathlib
import time

from ._common import connect


def main():
    robot = connect(__doc__, lambda p: p.add_argument('--out', default='.', help='directory for the saved JPEG files'))
    out = pathlib.Path(robot.cli_args.out)
    with robot:
        sensors = robot.start_sensors()
        for camera_id in robot.inventory()['cameras']:
            deadline = time.monotonic() + 10
            while sensors.latest(camera_id) is None and time.monotonic() < deadline:
                time.sleep(0.05)
            frame = sensors.latest(camera_id)
            if frame is None:
                print(camera_id, 'no frame received')
                continue
            path = out / f'{robot.team}_{camera_id}.jpg'
            path.write_bytes(frame.image)         # frame.image is a JPEG byte string
            print(f'{camera_id}: {frame.width}x{frame.height} {frame.encoding}, t={frame.metadata.acquisition_time_s:.3f} s, '
                  f'{sensors.rate_hz(camera_id):.1f} Hz, saved {path}')
            try:
                import cv2
                import numpy as np
                image = cv2.imdecode(np.frombuffer(frame.image, np.uint8), cv2.IMREAD_COLOR)
                print('  decoded with OpenCV:', image.shape)
            except ImportError:
                pass
        print('calibrations:', {k: (v.width, v.height, v.parent_frame) for k, v in robot.camera_calibrations.items()})


if __name__ == '__main__':
    main()

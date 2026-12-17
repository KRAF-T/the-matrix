"""Match minimal : conserver le robot dans la salle du trône pendant 100 secondes."""

import argparse

import cv2

from match_api import Robot, sensors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera-port", type=int, default=8765)
    parser.add_argument("--control-port", type=int, default=8766)
    parser.add_argument("--show", action="store_true")
    args = parser.parse_args()
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    with Robot(args.control_port) as robot, sensors(args.camera_port) as source:
        first = next(source)
        if first.lidar is None:
            raise RuntimeError("Le flux lidar est requis pour ce code de match")
        print("Capteurs connectés. Début du match.", flush=True)
        robot.start()
        robot.stop()
        next_report = 0.0
        for frame in source:
            image = frame.bgr("robot")
            _, ids, _ = detector.detectMarkers(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
            tags = 0 if ids is None else int((ids[:, 0] == 13).sum())
            visible = [distance for distance in frame.lidar if distance > 0]
            nearest = min(visible) if visible else None
            if frame.time_s >= next_report:
                distance = f"{nearest:.2f} m" if nearest is not None else "aucun retour"
                print(f"{frame.time_s:5.1f} s | tags pierre {tags} | lidar {distance} | robot à l'arrêt", flush=True)
                next_report += 10.0
            if args.show:
                cv2.imshow("Match - camera embarquee", image)
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    break
            if frame.time_s >= 100.0:
                break
        robot.stop()
        print("Match terminé. Objectif : 10 points pour le retour en zone, à vérifier sur la scène.", flush=True)
        if args.show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

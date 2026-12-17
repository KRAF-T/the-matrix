"""Match de démonstration : prélever une pierre puis la déposer dans un rempart."""

import argparse
import math
from pathlib import Path

import cv2

from match_api import Robot, sensors

SPEED = 0.35
TURN_RATE = 1.6


def angle_error(target, value):
    return math.atan2(math.sin(target - value), math.cos(target - value))


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--record", type=Path, help="Enregistrer la mosaïque brute à 15 images/s")
    args = parser.parse_args()
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    # World coordinates in metres, yellow side. Pose feedback is simulator ground truth.
    stages = [
        ("Tourner vers la carrière", "pose", (-1.16, 0.0, -math.pi / 2)),
        ("Rejoindre la carrière", "pose", (-0.53, 0.50, -math.pi / 2)),
        ("Approcher la pierre", "pose", (-0.25, 0.50, -math.pi / 2)),
        ("Fermer la pince", "grip", "close"),
        ("Soulever la pierre", "grip", "lift"),
        ("Dégager la pile", "pose", (-0.75, 0.50, -math.pi / 2)),
        ("Aller vers le rempart", "pose", (-0.75, 0.0, -math.pi / 2)),
        ("Descendre la pierre", "grip", "level1"),
        ("Déposer la pierre", "grip", "open"),
        ("Reculer du rempart", "pose", (-0.93, -0.35, -math.pi / 2)),
        ("Réorienter le robot", "pose", (-0.93, -0.35, math.pi / 2)),
        ("Retourner dans la salle", "pose", (-1.16, 0.0, math.pi / 2)),
    ]
    with Robot() as robot, sensors() as source:
        first = next(source)
        if first.lidar is None:
            raise RuntimeError("Le flux lidar est requis")
        robot.start()
        robot.gripper("level3")
        robot.gripper("open")
        stage = 0
        stage_started = None
        command_sent = False
        held = False
        next_report = -1.0
        route_failed = False
        writer = None
        written = 0
        previous_mosaic = None
        print("Match lancé : trajet vers une pierre, rempart puis retour.", flush=True)
        for frame in source:
            state = robot.status()
            if args.record:
                views = []
                for camera, label_text in (("central", "CENTRALE"), ("lateral", "LATERALE"), ("robot", "EMBARQUEE")):
                    view = cv2.resize(frame.bgr(camera), (320, 180), interpolation=cv2.INTER_AREA)
                    cv2.rectangle(view, (0, 0), (320, 23), (25, 30, 38), cv2.FILLED)
                    cv2.putText(view, f"{label_text}  {frame.time_s:05.1f}s", (7, 16),
                                cv2.FONT_HERSHEY_SIMPLEX, .42, (240, 240, 240), 1, cv2.LINE_AA)
                    views.append(view)
                mosaic = cv2.hconcat(views)
                if writer is None:
                    writer = cv2.VideoWriter(str(args.record), cv2.VideoWriter_fourcc(*"mp4v"), 15, (960, 180))
                    if not writer.isOpened():
                        raise RuntimeError(f"Impossible d'ouvrir la vidéo {args.record}")
                if previous_mosaic is None:
                    previous_mosaic = mosaic
                while written < 1500 and written / 15.0 < frame.time_s:
                    writer.write(previous_mosaic)
                    written += 1
                previous_mosaic = mosaic
            if state["ended"]:
                break
            if stage >= len(stages):
                robot.stop()
                if frame.time_s >= next_report:
                    message = "robot arrêté après blocage" if route_failed else "robot arrêté dans la salle du trône"
                    print(f"{frame.time_s:.1f} s — {message}", flush=True)
                    next_report = frame.time_s + 10
                continue
            label, kind, target = stages[stage]
            if stage_started is None:
                stage_started = frame.time_s
                command_sent = False
                print(f"{frame.time_s:.1f} s — {label}", flush=True)

            image = frame.bgr("robot")
            _, ids, _ = detector.detectMarkers(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
            detected = 0 if ids is None else int((ids[:, 0] == 13).sum())
            if args.show:
                cv2.putText(image, label, (12, 24), cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 255, 255), 2)
                cv2.imshow("Match - camera embarquee", image)
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    break

            done = False
            if kind == "pose":
                pose = state["odometry"]
                dx, dz = target[0] - pose["x"], target[1] - pose["z"]
                yaw = pose["yaw"]
                dyaw = angle_error(target[2], yaw)
                if abs(dyaw) > 0.008:
                    robot.drive(turn=clamp(dyaw * 1.8, -0.65, 0.65))
                elif math.hypot(dx, dz) > 0.002:
                    right = math.cos(yaw) * dx - math.sin(yaw) * dz
                    forward = -math.sin(yaw) * dx - math.cos(yaw) * dz
                    robot.drive(forward=clamp(forward * 2.5 / SPEED, -0.6, 0.6),
                                right=clamp(right * 2.5 / SPEED, -0.6, 0.6))
                else:
                    robot.stop()
                    done = True
                if frame.time_s - stage_started > 15:
                    print(f"Trajet interrompu : position non atteinte ({pose}).", flush=True)
                    robot.stop()
                    route_failed = True
                    stage = len(stages)
                    continue
            else:
                robot.stop()
                if not command_sent:
                    if target == "close" and detected == 0:
                        print("Aucun tag pierre visible : tentative de prise à la position prévue.", flush=True)
                    robot.gripper(target)
                    command_sent = True
                elapsed = frame.time_s - stage_started
                if elapsed >= (2.5 if target == "level1" else 0.6):
                    current = robot.status()["gripper"]
                    if target == "close":
                        held = current["holding"]
                        if not held:
                            print(f"Prise échouée ({current['status']}), arrêt de la stratégie.", flush=True)
                            route_failed = True
                            stage = len(stages)
                            continue
                    done = True
            if done:
                stage += 1
                stage_started = None
            if frame.time_s >= 96:
                print("Fin de match proche : arrêt.", flush=True)
                robot.stop()
                break
        robot.stop()
        if writer is not None:
            if state["ended"]:
                while written < 1500:
                    writer.write(previous_mosaic)
                    written += 1
            writer.release()
            print(f"Mosaïque : {written} images enregistrées", flush=True)
            if written != 1500:
                raise RuntimeError("Enregistrement incomplet, match interrompu")
        print("Fin du programme. La validation des points dépend de la position réelle de la pierre.", flush=True)
        if args.show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

"""Watch and optionally record the three annotated Eurobot camera feeds."""

import argparse
import csv
from contextlib import ExitStack, closing
from itertools import islice
from pathlib import Path

import cv2

from camera_stream import CAMERAS, frames

STONE_ID = 13
FPS = 30
LABELS = {"central": "CENTRALE", "lateral": "LATERALE", "robot": "EMBARQUEE"}
WINDOW = "Eurobot 2027 - vision ArUco"


def annotate(image, detector, camera, frame_id, time_s):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    count = 0
    if ids is not None:
        stone_tags = ids[:, 0] == STONE_ID
        count = int(stone_tags.sum())
        if count:
            selected = [corner for corner, is_stone in zip(corners, stone_tags) if is_stone]
            cv2.aruco.drawDetectedMarkers(image, selected, ids[stone_tags], (70, 255, 105))

    line = f"{LABELS[camera]}   |   Tags 13 : {count}   |   {time_s:05.2f}s   #{frame_id:04}"
    cv2.rectangle(image, (0, 0), (image.shape[1], 29), (24, 29, 37), cv2.FILLED)
    cv2.putText(image, line, (12, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.53, (240, 244, 250), 1, cv2.LINE_AA)
    return count


def open_writer(stack, path, image):
    height, width = image.shape[:2]
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (width, height))
    stack.callback(writer.release)
    if not writer.isOpened():
        raise OSError(f"Impossible d'ouvrir la vidéo {path}")
    return writer


def run(port, output, stats, duration, show):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(dictionary, parameters)
    target_frames = duration * FPS if output or stats else None
    if stats and stats.exists():
        raise FileExistsError(f"Le fichier existe déjà : {stats}")
    staging = None
    if output:
        staging = output.with_name(output.name + ".partial")
        if output.exists():
            raise FileExistsError(f"Le dossier existe déjà : {output}")
        staging.mkdir(parents=True, exist_ok=False)

    processed = 0
    detected_frames = dict.fromkeys(CAMERAS, 0)
    stats_rows = []
    with ExitStack() as stack:
        source = stack.enter_context(closing(frames(port)))
        if show:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
            cv2.resizeWindow(WINDOW, 1440, 270)
            stack.callback(cv2.destroyAllWindows)
        writers = {}
        for frame in islice(source, target_frames):
            if frame.frame_id != processed:
                raise ValueError(f"Trame {frame.frame_id} reçue, {processed} attendue")
            views = {}
            counts = []
            for camera in CAMERAS:
                image = frame.bgr(camera)
                count = annotate(image, detector, camera, frame.frame_id, frame.time_s)
                detected_frames[camera] += int(count > 0)
                counts.append(count)
                views[camera] = image
            if stats:
                stats_rows.append((frame.frame_id, frame.time_s, *counts))
            if staging or show:
                views["mosaique"] = cv2.hconcat(list(views.values()))
            if staging:
                if not writers:
                    writers = {name: open_writer(stack, staging / f"{name}.mp4", image)
                               for name, image in views.items()}
                for name, image in views.items():
                    writers[name].write(image)
            processed += 1
            if show:
                cv2.imshow(WINDOW, views["mosaique"])
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    break
            if processed % (5 * FPS) == 0:
                print(f"{processed} trames ({processed / FPS:.0f} s)", flush=True)

    for name, count in detected_frames.items():
        print(f"{name} : tag de pierre détecté sur {count}/{processed} trames")
    if target_frames is not None and processed != target_frames:
        detail = f", fichiers dans {staging}" if staging else ""
        raise RuntimeError(f"Séquence incomplète : {processed}/{target_frames} trames{detail}")
    if stats:
        stats.parent.mkdir(parents=True, exist_ok=True)
        with stats.open("x", encoding="utf-8", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(("frame_id", "time_s", *CAMERAS))
            writer.writerows(stats_rows)
    if staging:
        staging.rename(output)
        print(f"Vidéos enregistrées dans {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--record", type=Path, help="Nouveau dossier pour les quatre vidéos")
    parser.add_argument("--stats", type=Path, help="Nouveau CSV des détections par trame")
    parser.add_argument("--seconds", type=int, default=30)
    parser.add_argument("--no-window", action="store_true", help="Enregistrer sans fenêtre")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds doit être positif")
    if args.no_window and not (args.record or args.stats):
        parser.error("--no-window nécessite --record ou --stats")
    try:
        run(args.port, args.record, args.stats, args.seconds, not args.no_window)
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()

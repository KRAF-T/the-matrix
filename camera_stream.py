from __future__ import annotations

"""Receive synchronized camera images from the local Eurobot simulator."""

import argparse
import json
import socket
import struct
import sys
from collections.abc import Iterator
from dataclasses import dataclass

CAMERAS = ("central", "lateral", "robot")
HEADER = struct.Struct("<4sQdIII")


@dataclass(frozen=True)
class Frame:
    frame_id: int
    time_s: float
    jpeg: dict[str, bytes]
    lidar: tuple[float, ...] | None = None
    lidar_time_s: float | None = None
    acquisition_monotonic_us: int | None = None
    lidar_monotonic_us: int | None = None
    camera_sequences: dict[str, int] | None = None
    session_id: str | None = None
    calibration_ids: dict[str, str] | None = None
    camera_metadata: dict[str, dict] | None = None

    def bgr(self, camera: str):
        """Decode one image for OpenCV. Requires opencv-python and NumPy."""
        import cv2
        import numpy as np

        image = cv2.imdecode(np.frombuffer(self.jpeg[camera], np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f"Image JPEG invalide pour la caméra {camera}")
        return image


def frames(port: int = 8765, timeout: float = 10.0, token: str = "") -> Iterator[Frame]:
    """Yield one complete group at a time. Close the iterator to disconnect."""
    if not isinstance(token, str):
        raise ValueError("camera token must be a string")
    with socket.create_connection(("127.0.0.1", port), timeout) as connection:
        if token:
            connection.sendall(json.dumps({"action": "authenticate", "token": token}).encode() + b"\n")
        # SIMULATION-BATCH-SCALE-001: under the virtual clock every packet is acknowledged once the caller has
        # consumed it (it asks for the next one), and the timeout is counted in simulated time.
        clock = sys.modules.get("matrix_vclock_state")
        reader = clock.reader(connection, port, timeout) if clock is not None else None
        if reader is not None:
            connection.settimeout(max(timeout, 30.0))
        try:
            with connection.makefile("rb") as stream:
                consumed = 0
                while True:
                    if reader is not None:
                        reader.wait(consumed)
                    magic = stream.read(4)
                    if reader is not None:
                        reader.data()
                    if not magic:
                        break
                    consumed += 1
                    if magic == b"EVT5":
                        length = stream.read(4)
                        if len(length) != 4:
                            raise EOFError("En-tête EVT5 incomplet")
                        count, = struct.unpack("<I", length)
                        if not 0 < count <= 1_000_000:
                            raise ValueError("Taille EVT5 invalide")
                        raw = stream.read(count)
                        if len(raw) != count:
                            raise EOFError("Métadonnées EVT5 incomplètes")
                        envelope = json.loads(raw)
                        if envelope.get("schema_version") != 1:
                            raise ValueError("Version EVT5 inconnue")
                        images, sequences, calibrations, metadata = {}, {}, {}, {}
                        for camera in envelope["cameras"]:
                            name, size = camera["sensor_id"], camera["payload_size"]
                            if (name in images or not 0 < size <= 64_000_000
                                    or camera["session_id"] != envelope["session_id"] or camera["schema_version"] != 1
                                    or camera["acquisition_time_s"] != envelope["acquisition_time_s"]
                                    or camera["acquisition_monotonic_us"] != envelope["acquisition_monotonic_us"]
                                    or camera["encoding"] != "jpeg" or camera["frame_id"] != "camera_" + name
                                    or camera["width"] <= 0 or camera["height"] <= 0):
                                raise ValueError("Métadonnées caméra EVT5 invalides")
                            jpeg = stream.read(size)
                            if len(jpeg) != size:
                                raise EOFError("Image EVT5 incomplète")
                            images[name] = jpeg
                            sequences[name] = camera["sequence"]
                            calibrations[name] = camera["calibration_id"]
                            metadata[name] = camera
                        scan = envelope["lidar"]
                        yield Frame(envelope["sequence"], envelope["acquisition_time_s"], images,
                                    tuple(scan["distances"]), scan["time_s"],
                                    envelope["acquisition_monotonic_us"], scan["monotonic_us"],
                                    sequences, envelope["session_id"], calibrations, metadata)
                        continue
                    header = magic + stream.read(HEADER.size - 4)
                    if len(header) != HEADER.size:
                        raise EOFError("En-tête de trame incomplet")
                    magic, frame_id, time_s, *sizes = HEADER.unpack(header)
                    if magic not in (b"EVT1", b"EVT2", b"EVT3", b"EVT4") or any(size > 4_000_000 or (size == 0 and magic != b"EVT4") for size in sizes):
                        raise ValueError("En-tête de trame invalide")
                    images = {}
                    for camera, size in zip(CAMERAS, sizes):
                        if size == 0:
                            continue
                        jpeg = stream.read(size)
                        if len(jpeg) != size:
                            raise EOFError(f"Image incomplète pour la caméra {camera}")
                        images[camera] = jpeg
                    lidar = None
                    lidar_time = None
                    if magic in (b"EVT2", b"EVT3", b"EVT4"):
                        info = stream.read(12)
                        if len(info) != 12:
                            raise EOFError("En-tête lidar incomplet")
                        lidar_time, count = struct.unpack("<dI", info)
                        if count != 450:
                            raise ValueError(f"Nombre de points lidar invalide : {count}")
                        data = stream.read(count * 4)
                        if len(data) != count * 4:
                            raise EOFError("Balayage lidar incomplet")
                        lidar = struct.unpack(f"<{count}f", data)
                    acquisition_us = lidar_us = None
                    if magic in (b"EVT3", b"EVT4"):
                        clocks = stream.read(16)
                        if len(clocks) != 16:
                            raise EOFError("Horodatage monotone incomplet")
                        acquisition_us, lidar_us = struct.unpack("<QQ", clocks)
                    sequences = None
                    if magic == b"EVT4":
                        seq_data = stream.read(24)
                        if len(seq_data) != 24:
                            raise EOFError("Numéros de séquence incomplets")
                        sequences = dict(zip(CAMERAS, struct.unpack("<qqq", seq_data)))
                    yield Frame(frame_id, time_s, images, lidar, lidar_time, acquisition_us, lidar_us, sequences)
        finally:
            if reader is not None:
                reader.close()


def main() -> None:
    from contextlib import closing
    from itertools import islice

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--frames", type=int, default=10)
    args = parser.parse_args()
    with closing(frames(args.port)) as source:
        for frame in islice(source, args.frames):
            sizes = ", ".join(f"{camera}={len(jpeg)} o" for camera, jpeg in frame.jpeg.items())
            print(f"{frame.frame_id:05d}  t={frame.time_s:.3f}s  {sizes}")


if __name__ == "__main__":
    main()

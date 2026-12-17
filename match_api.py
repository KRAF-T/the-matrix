"""Client de commande du robot du simulateur de match Eurobot."""

import json
import socket
from contextlib import closing

from camera_stream import frames


class Robot:
    def __init__(self, port=8766):
        self.socket = socket.create_connection(("127.0.0.1", port), timeout=5)
        self.socket.settimeout(5)
        self.stream = self.socket.makefile("rb")

    def command(self, action, **values):
        message = json.dumps({"action": action, **values}, allow_nan=False).encode() + b"\n"
        self.socket.sendall(message)
        response = self.stream.readline(4097)
        if not response or len(response) > 4096:
            raise ConnectionError("Réponse de commande absente ou trop longue")
        result = json.loads(response)
        if not result["ok"]:
            raise RuntimeError(result["error"])
        return result

    def start(self):
        return self.command("start")

    def drive(self, forward=0.0, right=0.0, turn=0.0):
        """Vitesses normalisées -1..1 dans le repère du robot, à renouveler avant 0,5 s."""
        return self.command("drive", forward=forward, right=right, turn=turn)

    def gripper(self, command):
        """open, close, lift ou level1 à level3."""
        return self.command("gripper", command=command)

    def stop(self):
        return self.command("stop")

    def status(self):
        return self.command("status")

    def close(self):
        try:
            self.stop()
        except (OSError, RuntimeError, ConnectionError):
            pass
        self.stream.close()
        self.socket.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def sensors(port=8765):
    """Trames caméra et lidar, à fermer après utilisation."""
    return closing(frames(port))

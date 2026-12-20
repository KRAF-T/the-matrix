"""Client for the experimental local hardware laboratory, separate from a match."""
from __future__ import annotations

import json
import socket
from dataclasses import dataclass


@dataclass(frozen=True)
class RangeSample:
    sensor_id: str
    team: str
    sequence: int
    timestamp_s: float
    available_at_s: float
    frame: str
    distance_m: float | None
    status: str


@dataclass(frozen=True)
class DepthFrame:
    sensor_id: str
    team: str
    sequence: int
    timestamp_s: float
    available_at_s: float
    frame: str
    rows: int
    columns: int
    distances_m: tuple
    statuses: tuple


@dataclass(frozen=True)
class ContactSample:
    sensor_id: str
    team: str
    sequence: int
    timestamp_s: float
    available_at_s: float
    frame: str
    active: bool


class LabRobot:
    """One loopback-only laboratory client; commands are not match controls."""
    def __init__(self, port=29991, timeout=5.0):
        self._socket = socket.create_connection(('127.0.0.1', port), timeout)
        self._file = self._socket.makefile('rwb')

    def _request(self, action, **values):
        self._file.write((json.dumps({'action': action, **values}, allow_nan=False) + '\n').encode())
        self._file.flush()
        line = self._file.readline()
        if not line:
            raise ConnectionError('laboratory disconnected')
        result = json.loads(line)
        if not result.get('ok'):
            raise ValueError(result.get('error', 'laboratory request failed'))
        return result

    @property
    def configuration(self):
        return self._request('configuration')['configuration']

    def range_samples(self):
        return [RangeSample(sensor_id=s['id'], team=s['team'], sequence=s['sequence'],
                            timestamp_s=s['timestamp_s'], available_at_s=s['available_at_s'],
                            frame=s['frame'], distance_m=s['distance_m'], status=s['status'])
                for s in self._request('samples')['samples']]

    def depth_frames(self):
        return [DepthFrame(sensor_id=s["id"], team=s["team"], sequence=s["sequence"],
                           timestamp_s=s["timestamp_s"], available_at_s=s["available_at_s"],
                           frame=s["frame"], rows=s["rows"], columns=s["columns"],
                           distances_m=tuple(s["distances_m"]), statuses=tuple(s["statuses"]))
                for s in self._request("tof_samples")["samples"]]

    def contact_samples(self):
        return [ContactSample(sensor_id=s["id"], team=s["team"], sequence=s["sequence"],
                              timestamp_s=s["timestamp_s"], available_at_s=s["available_at_s"],
                              frame=s["frame"], active=s["active"])
                for s in self._request("contact_samples")["samples"]]

    def advance(self, distance_m):
        """Move the sensor rig in discrete steps; this is not physical robot motion."""
        self._request('advance', distance_m=distance_m)

    def reset(self):
        self._request('reset')

    def close(self):
        self._file.close()
        self._socket.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

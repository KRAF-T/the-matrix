"""Team station program (off-board computer with the fixed cameras and the PAMI radio).

    python3 -m team_station.main [--log runs/station.jsonl] [--no-cameras]

Ports default to MATRIX_STATION_PORT / MATRIX_STATION_CAMERA_PORT (set by the supervisor).  From
``--decide-from`` (sim s) it re-evaluates the path choice every ``--period-sim`` s and radios each PAMI its path;
the last change is allowed until ``--final-decision`` (the PAMIs leave at 85.25 s and then ignore new paths).
"""
from __future__ import annotations

import argparse
import json
import sys
import threading
import time

from pami.link import StationLink, station_frames
from .selection import choose


class LatestFrame:
    """Background receiver keeping only the newest frame group (processing must never lag the match)."""

    def __init__(self, port):
        self.port, self.frame, self.received, self.error = port, None, 0, None
        self._lock, self._stop = threading.Lock(), threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="station-cameras")
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                source = station_frames(self.port, timeout=2.0)
                for frame in source:
                    with self._lock:
                        self.frame, self.received = frame, self.received + 1
                    if self._stop.is_set():
                        break
                source.close()
            except (OSError, EOFError, ValueError) as exc:
                self.error = exc
                self._stop.wait(0.5)

    def take(self):
        with self._lock:
            frame, self.frame = self.frame, None
            return frame

    def close(self):
        self._stop.set()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument("--camera-port", type=int, default=None)
    parser.add_argument("--no-cameras", action="store_true", help="choose without perception (no obstacle known)")
    parser.add_argument("--decide-from", type=float, default=80.0)
    parser.add_argument("--final-decision", type=float, default=85.0)
    parser.add_argument("--period-sim", type=float, default=0.5)
    parser.add_argument("--log", default=None)
    parser.add_argument("--connect-timeout", type=float, default=30.0)
    args = parser.parse_args(argv)

    deadline = time.monotonic() + args.connect_timeout
    while True:
        try:
            link = StationLink(args.port)
            break
        except OSError:
            if time.monotonic() > deadline:
                raise
            time.sleep(0.2)
    log = open(args.log, "a", encoding="utf-8") if args.log else None

    def record(event, **data):
        line = {"event": event, **data}
        if log:
            log.write(json.dumps(line) + "\n")
            log.flush()
        if event in ("decision", "ack", "nack", "perception_off", "summary"):
            print("station:", json.dumps(line, ensure_ascii=False), flush=True)

    tracker, feed = None, None
    if not args.no_cameras:
        try:
            from .perception import RobotTracker
            calibrations = link.calibrations()
            tracker = RobotTracker(link.team, calibrations)
            feed = LatestFrame(args.camera_port)
            record("perception_on", cameras=sorted(calibrations))
        except ImportError as exc:          # OpenCV missing
            record("perception_off", reason=str(exc))
    else:
        record("perception_off", reason="--no-cameras")

    sent, acked, last_eval = {}, {}, -1.0
    current = None
    try:
        while True:
            samples = link.samples()
            now = samples.clock.time_s
            for message in samples.radio:
                payload = message.payload
                if payload.get("type") in ("ack", "nack"):
                    acked[message.sender] = payload
                    record(payload["type"], pami=message.sender, t=now, payload=payload)
                elif payload.get("type") == "telemetry":
                    record("telemetry", pami=message.sender, t=now, **{k: v for k, v in payload.items() if k != "type"})
            if samples.clock.ended:
                break
            if feed is not None and (frame := feed.take()) is not None:
                tracker.update(frame)
            if samples.clock.started and args.decide_from <= now <= args.final_decision and now - last_eval >= args.period_sim:
                last_eval = now
                obstacles = tracker.obstacles(now) if tracker else []
                choice = choose(link.pamis, link.team, obstacles)
                if current is None or choice.assignment != current.assignment:
                    current = choice
                    record("decision", t=now, assignment=choice.assignment, distinct_douves=choice.distinct_douves,
                           length_m=round(choice.total_length_m, 2),
                           clearances={k: round(v, 2) for k, v in choice.clearances.items()},
                           seen=tracker.describe(now) if tracker else None,
                           frames=feed.received if feed else 0)
                for pami_id, path_id in current.assignment.items():
                    ack = acked.get(pami_id)
                    if ack and ack.get("path_id") == path_id:
                        continue
                    if sent.get(pami_id, (None, -1))[0] != path_id or now - sent[pami_id][1] > 0.3:
                        link.radio_send(pami_id, {"type": "path", "path_id": path_id, "decided_at_s": now})
                        sent[pami_id] = (path_id, now)
            time.sleep(0.01)
    except (ConnectionError, OSError) as exc:
        print(f"station: lien perdu ({exc})", file=sys.stderr, flush=True)
    finally:
        record("summary", assignment=current.assignment if current else {}, acks=acked,
               frames=feed.received if feed else 0, seen=tracker.describe(samples.clock.time_s) if tracker else None)
        if feed:
            feed.close()
        if log:
            log.close()
        link.close()


if __name__ == "__main__":
    main()

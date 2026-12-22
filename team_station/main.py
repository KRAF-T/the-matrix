"""Team station program (off-board computer with the PAMI radio and a perception source).

    python3 -m team_station.main [--log runs/station.jsonl] [--perception beacons|cameras|none] [--unknown-policy allow|avoid]

Ports default to MATRIX_STATION_PORT / MATRIX_STATION_CAMERA_PORT (set by the supervisor).  From ``--decide-from``
(sim s) the station re-evaluates the path choice every ``--period-sim`` s until ``--final-decision``.  Each change
becomes a new assignment version for the PAMIs concerned, including "stay home" (a revocation); the current
version is resent until it is acknowledged, up to ``--send-until`` (just before the PAMIs leave).

Perception is an ``ObservationSource`` (``team_station.observations``): ``beacons`` receives the observations and
coverage grids analysed by the team's beacon computers (no video; address and key from
MATRIX_STATION_BEACON_PORT / MATRIX_STATION_BEACON_KEY, set by the supervisor); ``cameras`` analyses the
fixed-camera JPEGs locally (previous, temporary source); ``none`` observes nothing, so every path is unknown.
``auto`` (default) is ``beacons`` when the supervisor provides them, else ``cameras``.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

from pami.assignment import StationAssignments
from pami.link import StationLink
from .intent import defer_own_robot
from .observations import NoPerception, WorldModel
from .selection import choose


def build_sources(kind, link, camera_port, record, beacon_port=None, beacon_key=None):
    if kind == "auto":
        kind = "beacons" if beacon_port and beacon_key else "cameras"
    if kind == "beacons":
        if not (beacon_port and beacon_key):
            raise SystemExit("--perception beacons needs MATRIX_STATION_BEACON_PORT and MATRIX_STATION_BEACON_KEY")
        from .beacons import BeaconSource
        source = BeaconSource(link.team, bytes.fromhex(beacon_key), int(beacon_port))
        record("perception_on", source=source.name, port=int(beacon_port))
        return [source]
    if kind == "none":
        record("perception_off", reason="--perception none")
        return [NoPerception()]
    try:
        from .perception import CameraTagSource
        calibrations = link.calibrations()
        source = CameraTagSource(link.team, calibrations, camera_port)
        record("perception_on", source=source.name, cameras=sorted(calibrations))
        return [source]
    except ImportError as exc:          # OpenCV missing
        record("perception_off", reason=str(exc))
        return [NoPerception()]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument("--camera-port", type=int, default=None)
    parser.add_argument("--perception", choices=("auto", "beacons", "cameras", "none"), default="auto")
    parser.add_argument("--beacon-port", type=int, default=os.environ.get("MATRIX_STATION_BEACON_PORT"))
    parser.add_argument("--no-cameras", action="store_true", help="same as --perception none")
    parser.add_argument("--unknown-policy", choices=("allow", "avoid"), default="allow",
                        help="use paths through unobserved areas (allow, ranked last) or never (avoid)")
    parser.add_argument("--decide-from", type=float, default=80.0)
    parser.add_argument("--final-decision", type=float, default=85.0)
    parser.add_argument("--send-until", type=float, default=85.2, help="last resend of unacknowledged decisions")
    parser.add_argument("--own-clear-limit", type=float, default=89.0,
                        help="main robot in the way of a path but reporting (intent link) that it will be out by this match time "
                             "at the latest: the path stays usable, the PAMI waits for the way to clear (0 = never)")
    parser.add_argument("--intent-max-age", type=float, default=1.5, help="oldest robot message still trusted (s)")
    parser.add_argument("--period-sim", type=float, default=0.5)
    parser.add_argument("--resend-after", type=float, default=0.3)
    parser.add_argument("--log", default=None)
    parser.add_argument("--connect-timeout", type=float, default=30.0)
    args = parser.parse_args(argv)
    perception = "none" if args.no_cameras else args.perception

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
        if event in ("decision", "ack", "nack", "reply_check", "unconfirmed", "perception_off", "perception_on",
                     "summary", "radio_error"):
            print("station:", json.dumps(line, ensure_ascii=False), flush=True)

    sources = build_sources(perception, link, args.camera_port, record, args.beacon_port,
                            os.environ.get("MATRIX_STATION_BEACON_KEY"))
    intents = None
    if os.environ.get("MATRIX_STATION_INTENT_PORT") and os.environ.get("MATRIX_STATION_INTENT_KEY"):
        from .intent import IntentSource
        intents = IntentSource(link.team, bytes.fromhex(os.environ["MATRIX_STATION_INTENT_KEY"]),
                               int(os.environ["MATRIX_STATION_INTENT_PORT"]))
        sources.append(intents)
        record("intent_on", port=int(os.environ["MATRIX_STATION_INTENT_PORT"]))
    world = WorldModel(sources)
    assignments = StationAssignments(resend_after_s=args.resend_after)
    current, last_eval, now, warned = None, -1.0, 0.0, False
    try:
        while True:
            samples = link.samples()
            now = samples.clock.time_s
            for message in samples.radio:
                payload = message.payload
                kind = payload.get("type")
                if kind in ("ack", "nack", "stale"):
                    verdict = assignments.on_reply(message.sender, payload, now)
                    record("ack" if verdict == "confirmed" else "nack" if verdict == "refused" else "reply_check",
                           pami=message.sender, t=now, verdict=verdict, payload=payload)
                elif kind == "telemetry":
                    record("telemetry", pami=message.sender, t=now, **{k: v for k, v in payload.items() if k != "type"})
            if samples.clock.ended:
                break
            world.update(now)
            if samples.clock.started and args.decide_from <= now <= args.final_decision and now - last_eval >= args.period_sim:
                last_eval = now
                # our own robot announces it will leave: a PAMI that finds it in the way stops 0.40 m before it and resumes
                # (pami.controller), so the path is not refused.  Anything else on the path still is.
                obstacles, deferred = defer_own_robot(intents, now, world.obstacles(now), args.own_clear_limit,
                                                      args.intent_max_age)
                choice = choose(link.pamis, link.team, obstacles, state=world.state, now_s=now,
                                unknown_policy=args.unknown_policy)
                changed = assignments.decide(now, choice.assignment, link.pamis)
                record("check", t=now, assignment=choice.assignment, status=choice.status,
                       deferred_own=[[round(o.x, 2), round(o.y, 2)] for o in deferred],
                       obstacles=[[o.label, round(o.x, 2), round(o.y, 2)] for o in obstacles])
                if changed or current is None:
                    record("decision", t=now, assignment=choice.assignment, changed=changed,
                           versions={i: assignments.links[i].version for i in changed},
                           distinct_douves=choice.distinct_douves, unknown_paths=choice.unknown_paths,
                           length_m=round(choice.total_length_m, 2),
                           status=choice.status, unknown={k: round(v, 2) for k, v in choice.unknown.items()},
                           occluded={k: round(v, 2) for k, v in choice.occluded.items()},
                           clearances={k: round(v, 2) for k, v in choice.clearances.items()},
                           world=world.describe(now), **({"intent": intents.latest(now)} if intents else {}),
                           **({"deferred_own": [[round(o.x, 2), round(o.y, 2)] for o in deferred]} if deferred else {}))
                current = choice
            if samples.clock.started and now <= args.send_until:
                for pami_id, payload in assignments.due(now):
                    try:
                        link.radio_send(pami_id, payload)
                    except RuntimeError as exc:
                        record("radio_error", pami=pami_id, t=now, error=str(exc))
            elif now > args.send_until and not warned:
                warned = True
                pending = assignments.pending()
                if pending:      # these PAMIs act on an older decision, or on their on-board default plan
                    record("unconfirmed", t=now, pamis=pending, detail=assignments.summary()["pamis"])
            time.sleep(0.01)
    except (ConnectionError, OSError) as exc:
        print(f"station: lien perdu ({exc})", file=sys.stderr, flush=True)
    finally:
        record("summary", assignment=current.assignment if current else {}, assignments=assignments.summary(),
               world=world.describe(now))
        world.close()
        if log:
            log.close()
        link.close()


if __name__ == "__main__":
    main()

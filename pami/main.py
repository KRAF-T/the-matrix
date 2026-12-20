"""PAMI program: one process per PAMI, like one firmware per board.

    python3 -m pami.main --port 8780 [--log runs/pami_1.jsonl]

The port defaults to MATRIX_PAMI_PORT (set by the supervisor).  The loop runs on simulated time: it drains the
samples (encoders, range, radio), steps the controller and renews the wheel command before its watchdog.
The radio is best effort: a refused or failed send is logged and never stops the PAMI (local autonomy).
"""
from __future__ import annotations

import argparse
import json
import sys
import time

from .controller import PamiController, PamiPolicy
from .link import PamiLink


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument("--log", default=None, help="JSONL decision log")
    parser.add_argument("--period", type=float, default=0.01, help="wall-clock polling period, s")
    parser.add_argument("--fallback-path", default=None,
                        help="path id used if no assignment ever arrives (default: the écurie's on-board plan)")
    parser.add_argument("--no-autonomous-fallback", action="store_true",
                        help="stay home if no assignment ever arrives (instead of the on-board default plan)")
    parser.add_argument("--no-return-blocks", action="store_true", help="treat a TF-Luna no-return frame as not clear")
    parser.add_argument("--connect-timeout", type=float, default=30.0)
    args = parser.parse_args(argv)

    deadline = time.monotonic() + args.connect_timeout
    while True:
        try:
            link = PamiLink(args.port)
            break
        except OSError:
            if time.monotonic() > deadline:
                raise
            time.sleep(0.2)
    policy = PamiPolicy(fallback_path_id=args.fallback_path, no_return_is_clear=not args.no_return_blocks,
                        autonomous_fallback=not args.no_autonomous_fallback)
    controller = PamiController(link.ecurie, link.profile, policy)
    log = open(args.log, "a", encoding="utf-8") if args.log else None
    print(f"{link.pami_id}: écurie {link.ecurie}, attente du chemin", flush=True)
    last_telemetry, last_state, logged_events = -1.0, None, 0
    radio_errors = 0

    def send(payload):
        nonlocal radio_errors
        try:
            link.radio_send(payload)
        except RuntimeError as exc:          # refused by the radio (too large, ...): the PAMI carries on
            radio_errors += 1
            controller.events.append({"t": controller.events[-1]["t"] if controller.events else 0.0,
                                      "event": "radio_error", "detail": str(exc)})
    try:
        while True:
            samples = link.samples()
            clock = samples.clock
            for sample in samples.encoders:
                controller.on_encoders(sample)
            for sample in samples.ranges:
                controller.on_range(sample)
            for message in samples.radio:
                reply = controller.on_radio(message, clock.time_s)
                if reply is not None:
                    send(reply)
            if clock.ended:
                break
            if not clock.started:
                time.sleep(args.period)
                continue
            command = controller.step(clock.time_s, clock.match_duration_s)
            if command.left_m_s == 0.0 and command.right_m_s == 0.0:
                link.stop()
            else:
                link.wheels(command.left_m_s, command.right_m_s)
            if clock.time_s - last_telemetry >= 0.5 or command.state != last_state:
                send(controller.telemetry())
                last_telemetry, last_state = clock.time_s, command.state
            if log:
                for event in controller.events[logged_events:]:
                    log.write(json.dumps({"pami": link.pami_id, **event}) + "\n")
                logged_events = len(controller.events)
                log.write(json.dumps({"pami": link.pami_id, "t": clock.time_s, "state": command.state,
                                      "reason": command.reason, "cmd": [command.left_m_s, command.right_m_s],
                                      "odometry": controller.telemetry()["odometry_team"]}) + "\n")
            time.sleep(args.period)
    except (ConnectionError, OSError) as exc:
        print(f"{link.pami_id}: lien perdu ({exc})", file=sys.stderr, flush=True)
    finally:
        link.stop()
        for event in controller.events:
            print(f"{link.pami_id} {event['t']:7.2f} s {event['event']} {event['detail']}", flush=True)
        summary = {"pami": link.pami_id, "event": "summary", "state": controller.state,
                   "path_id": controller.path.path_id if controller.path else None, "path_source": controller.path_source,
                   "assignment": {"version": controller.assignment.version, **controller.assignment.counts},
                   "radio_errors": radio_errors}
        print(f"{link.pami_id} résumé {json.dumps(summary, ensure_ascii=False)}", flush=True)
        if log:
            log.write(json.dumps(summary) + "\n")
        if log:
            log.close()
        link.close()


if __name__ == "__main__":
    main()

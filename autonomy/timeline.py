"""Print the decision timeline of a run (evaluation tooling): ``python -m autonomy.timeline runs/full1``."""
import json
import sys

KINDS = ("transition", "failure", "cycle_skipped", "release", "route", "replan", "hold_start", "hold_end", "grasp_result",
         "time_guard", "target", "level_update")


def main(run):
    for line in open(f"{run}/controller.jsonl"):
        r = json.loads(line)
        if r["kind"] not in KINDS:
            continue
        r.pop("wall", None)
        k = r.pop("kind")
        t = r.pop("t", 0.0)
        extra = {a: (round(b, 3) if isinstance(b, float) else b) for a, b in r.items() if a not in ("columns", "tracks")}
        if "waypoints" in extra:
            extra["waypoints"] = [[round(c, 2) for c in w] for w in extra["waypoints"]]
        print(f"{t:6.1f} {k:13s} {extra}")


if __name__ == "__main__":
    main(sys.argv[1])

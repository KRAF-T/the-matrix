"""Sweep the controller bench: maneuvers x loop rates x latency/jitter x drivetrain profiles, legacy vs new.

    .venv/bin/python -m validation.control_bench.run_bench --out docs/control-loop-stability
    .venv/bin/python -m validation.control_bench.run_bench --quick        # nominal profile only, no plots

Writes ``bench.json`` (every run's metrics), ``bench.md`` (summary tables) and SVG convergence / trajectory plots.
The legacy controller is the one of the fast-stack-match branch (``legacy_control.py``, copied verbatim).
Everything is simulated time and deterministic (one seed per run).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import autonomy.control as new_control  # noqa: E402
from validation.control_bench.plant import ESTIMATES, PROFILES, TimingProfile, run_maneuver  # noqa: E402
from validation.control_bench.scenarios import MANEUVERS, RATES_HZ  # noqa: E402
from validation.control_bench.svg import line_chart  # noqa: E402


def load_legacy():
    import types
    src = (Path(__file__).parent / "legacy_control.py").read_text().replace("from .geometry", "from autonomy.geometry")
    mod = types.ModuleType("legacy_control")
    sys.modules["legacy_control"] = mod          # dataclasses look their module up
    exec(compile(src, "legacy_control.py", "exec"), mod.__dict__)
    return mod


CONTROLLERS = {"legacy": load_legacy(), "new": new_control}

# Delay conditions: command latency (bridge + queue) and loop-period jitter.  "mirror_before" reproduces the
# mirror match measured before this work: 65 ms round trip, period jitter up to x2.
TIMINGS = {
    "ideal": dict(jitter=0.0, latency_s=0.0, latency_jitter_s=0.0, pose_age_s=0.01),
    "nominal": dict(jitter=0.2, latency_s=0.01, latency_jitter_s=0.005, pose_age_s=0.025),
    "laggy": dict(jitter=0.5, latency_s=0.06, latency_jitter_s=0.03, pose_age_s=0.05),
    "stalls": dict(jitter=0.3, latency_s=0.02, latency_jitter_s=0.01, pose_age_s=0.03, stall_every_s=1.5, stall_s=0.25),
}


def sweep(profiles, timings, estimates, rates, seeds):
    rows = []
    for profile in profiles:
        for tname in timings:
            for ename in estimates:
                for rate in rates:
                    for m in MANEUVERS:
                        for cname, mod in CONTROLLERS.items():
                            for seed in seeds:
                                timing = TimingProfile(rate_hz=rate, **TIMINGS[tname])
                                _, met = run_maneuver(mod.PoseController, mod.MotionLimits, m, PROFILES[profile], timing,
                                                      ESTIMATES[ename], seed=seed, control_module=mod)
                                rows.append({"controller": cname, "profile": profile, "timing": tname, "estimate": ename,
                                             "rate_hz": rate, "maneuver": m.name, "seed": seed, **met})
    return rows


def aggregate(rows, keys):
    groups = {}
    for r in rows:
        groups.setdefault(tuple(r[k] for k in keys), []).append(r)
    out = []
    for k, rs in groups.items():
        n = len(rs)
        done = [r for r in rs if r["converged"]]
        out.append({**dict(zip(keys, k)), "n": n, "converged": len(done) / n,
                    "mean_time_s": sum(r["done_t"] for r in done) / len(done) if done else None,
                    "reversals": sum(r["reversals"] + r["turn_reversals"] for r in rs) / n,
                    "max_overshoot_mm": 1000 * max(r["overshoot_m"] for r in rs),
                    "post_done_commands": sum(r["post_done_commands"] for r in rs)})
    return out


def table(agg, keys, title):
    lines = [f"### {title}", "", "| " + " | ".join(keys) + " | converged | mean time (s) | reversals/run | max overshoot (mm) |",
             "|" + "---|" * (len(keys) + 4)]
    for a in sorted(agg, key=lambda a: tuple((0, a[k], "") if isinstance(a[k], (int, float)) else (1, 0, str(a[k])) for k in keys)):
        t = "—" if a["mean_time_s"] is None else f"{a['mean_time_s']:.2f}"
        lines.append("| " + " | ".join(str(a[k]) for k in keys) +
                     f" | {100 * a['converged']:.0f} % | {t} | {a['reversals']:.1f} | {a['max_overshoot_mm']:.0f} |")
    return "\n".join(lines) + "\n"


def plots(out: Path):
    out.mkdir(parents=True, exist_ok=True)
    files = []
    for mname in ("long_position", "mecanum_combined", "drop_pose", "stack_transport", "precise_approach"):
        m = next(x for x in MANEUVERS if x.name == mname)
        for tname in ("nominal", "laggy"):
            series_err, series_xy = [], []
            for rate in (8, 30):
                for cname, mod in CONTROLLERS.items():
                    trace, _ = run_maneuver(mod.PoseController, mod.MotionLimits, m, PROFILES["nominal"],
                                            TimingProfile(rate_hz=rate, **TIMINGS[tname]), ESTIMATES["smooth"], seed=1,
                                            control_module=mod)
                    g = m.goal
                    err = [(t, 1000 * math.hypot(p[0] - g.x, p[1] - g.y)) for t, p in zip(trace.t, trace.truth)]
                    series_err.append((f"{cname} {rate} Hz", err))
                    series_xy.append((f"{cname} {rate} Hz", [(p[0], p[1]) for p in trace.truth]))
            tol = 1000 * m.limits["pos_tolerance"]
            name = f"convergence_{mname}_{tname}.svg"
            (out / name).write_text(line_chart(series_err, title=f"{mname} — distance to goal ({tname} delays)",
                                               xlabel="simulated time (s)", ylabel="truth error (mm, log10)",
                                               hlines=[(tol, f"tolerance {tol:g} mm")], ylim=None)
                                    if False else _log_chart(series_err, mname, tname, tol))
            files.append(name)
            name = f"trajectory_{mname}_{tname}.svg"
            (out / name).write_text(line_chart(series_xy, title=f"{mname} — path ({tname} delays)", xlabel="x (m)",
                                               ylabel="y (m)", equal_aspect=True))
            files.append(name)
    return files


def _log_chart(series, mname, tname, tol):
    logged = [(label, [(t, math.log10(max(e, 0.05))) for t, e in s]) for label, s in series]
    return line_chart(logged, title=f"{mname} — distance to goal ({tname} delays)", xlabel="simulated time (s)",
                      ylabel="log10(truth error / mm)", hlines=[(math.log10(tol), f"tolerance {tol:g} mm")])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(ROOT / "runs" / "control-bench"))
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--seeds", type=int, default=3)
    args = ap.parse_args(argv)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    profiles = ["nominal"] if args.quick else list(PROFILES)
    rows = sweep(profiles, list(TIMINGS), list(ESTIMATES), RATES_HZ, range(args.seeds))
    (out / "bench.json").write_text(json.dumps(rows))
    md = ["# Controller bench (simulated plant)", "",
          f"{len(rows)} runs: {len(MANEUVERS)} maneuvers x {len(RATES_HZ)} rates x {len(TIMINGS)} delay conditions x "
          f"{len(ESTIMATES)} estimate profiles x {len(profiles)} drivetrain profiles x {args.seeds} seeds x 2 controllers.",
          "", "Delay conditions: " + "; ".join(f"`{k}` {v}" for k, v in TIMINGS.items()), ""]
    md.append(table(aggregate(rows, ["controller", "rate_hz"]), ["controller", "rate_hz"], "By loop rate"))
    md.append(table(aggregate(rows, ["controller", "timing"]), ["controller", "timing"], "By delay condition"))
    md.append(table(aggregate(rows, ["controller", "maneuver"]), ["controller", "maneuver"], "By maneuver"))
    md.append(table(aggregate(rows, ["controller", "profile"]), ["controller", "profile"], "By drivetrain profile"))
    md.append(table(aggregate(rows, ["controller", "estimate"]), ["controller", "estimate"], "By estimate profile"))
    if not args.quick:
        files = plots(out)
        md.append("### Plots\n\n" + "\n".join(f"* [{f}]({f})" for f in files) + "\n")
    (out / "bench.md").write_text("\n".join(md))
    print("\n".join(md[:3]))
    print(table(aggregate(rows, ["controller", "rate_hz"]), ["controller", "rate_hz"], "By loop rate"))
    return 0


if __name__ == "__main__":
    sys.exit(main())

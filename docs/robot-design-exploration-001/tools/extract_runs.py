"""Extrait des traces `runs/` (ignorées par git) un jeu de résultats bruts légers et versionnable.

Usage, depuis la racine du dépôt qui contient `runs/` :
    python3 docs/robot-design-exploration-001/tools/extract_runs.py runs docs/robot-design-exploration-001/donnees

Pour chaque essai : configurations, résumé du contrôleur, métriques, journal de décisions filtré
(`timeline.jsonl`), instantané final de vérité terrain (`gt_final.json`), trajectoire à 1 Hz
(`gt_1hz.jsonl` : poses des robots et pierres déplacées) et les empreintes SHA-256 des fichiers
d'origine. `resultats.csv` agrège une ligne par match-robot.
Le `score.json` enregistré pendant la série est recopié tel quel ; `verify_results.py` recalcule tous les scores
avec `autonomy/scoring.py` à partir de `gt_final.json` et les compare.
"""
from __future__ import annotations

import csv
import hashlib
import json
import shutil
import sys
from pathlib import Path

KINDS = {"start", "transition", "failure", "cycle_skipped", "release", "route", "replan", "hold_start", "hold_end",
         "grasp_result", "grasp_nudge", "time_guard", "target", "level_update", "selection", "final_approach",
         "match_ended", "runner_error"}
STATES = ["INIT", "DEPARTURE", "TARGET_SELECTION", "APPROACH", "ALIGNMENT", "GRASP", "LIFT", "TRANSPORT", "RELEASE", "RETURN"]

# (nom du jeu, dossier de l'essai jaune (contient evaluation/), journal bleu éventuel)
RUNS = [(f"series/m{i}", f"series/m{i}/yellow", f"series/m{i}/blue.jsonl") for i in range(1, 6)] + [
    ("full22", "full22", None), ("full_dashboard", "full_dashboard", None),
    ("full_blue_moving", "full_blue_moving", None), ("baseline0", "baseline0", None)]


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def timeline(src: Path, dst: Path) -> list[dict]:
    rows = []
    with open(src) as f, open(dst, "w") as out:
        for line in f:
            r = json.loads(line)
            if r["kind"] in KINDS:
                r.pop("wall", None)
                out.write(json.dumps(r, separators=(",", ":")) + "\n")
                rows.append(r)
    return rows


def phases(rows: list[dict], end: float = 100.0) -> dict:
    dur = {s: 0.0 for s in STATES}
    cur, t0 = "INIT", 0.0
    for r in rows:
        if r["kind"] == "transition":
            dur[r["previous"]] = dur.get(r["previous"], 0.0) + r["t"] - t0
            cur, t0 = r["state"], r["t"]
    stop = t0 if cur == "SAFE_STOP" else None
    if cur != "SAFE_STOP":
        dur[cur] = dur.get(cur, 0.0) + end - t0
    grasps = [r for r in rows if r["kind"] == "grasp_result"]
    return {**{f"t_{s}": round(v, 2) for s, v in dur.items()},
            "grasp_attempts": len(grasps), "grasp_failures": sum(not g["success"] for g in grasps),
            "releases": sum(r["kind"] == "release" for r in rows),
            "holds": sum(r["kind"] == "hold_start" for r in rows),
            "final_state": cur, "stop_t": None if stop is None else round(stop, 2)}


def ground_truth(src: Path, dst_dir: Path) -> None:
    rows = [json.loads(l) for l in open(src) if l.strip()]
    (dst_dir / "gt_final.json").write_text(json.dumps(rows[-1], indent=1))
    first = rows[0]["stones"]
    with open(dst_dir / "gt_1hz.jsonl", "w") as out:
        next_t = 0.0
        for r in rows:
            if r["t"] + 1e-9 < next_t:
                continue
            next_t = int(r["t"]) + 1.0
            moved = [{"i": i, **{k: s[k] for k in ("x", "y", "z", "long_axis_yaw", "tilt")}}
                     for i, s in enumerate(r["stones"])
                     if abs(s["x"] - first[i]["x"]) + abs(s["y"] - first[i]["y"]) + abs(s["z"] - first[i]["z"]) > 0.01]
            out.write(json.dumps({"t": round(r["t"], 3), "robot": r["robot"], "opponent": r.get("opponent"),
                                  "collision_stalled": r.get("collision_stalled"), "moved_stones": moved},
                                 separators=(",", ":")) + "\n")


def main(runs_root: str, dest: str) -> None:
    root, dest = Path(runs_root), Path(dest)
    if dest.exists():
        shutil.rmtree(dest / "essais", ignore_errors=True)
    table, manifest = [], {}
    for name, ydir, blue in RUNS:
        src, dst = root / ydir, dest / "essais" / name
        dst.mkdir(parents=True, exist_ok=True)
        manifest[name] = {}
        for fn in ("run_config.json", "sim_config.json", "summary.json", "metrics.json"):
            if (src / fn).exists():
                shutil.copy(src / fn, dst / fn)
        for fn in ("controller.jsonl", "evaluation/ground_truth.jsonl", "godot.log"):
            if (src / fn).exists():
                manifest[name][f"{ydir}/{fn}"] = sha256(src / fn)
        ground_truth(src / "evaluation" / "ground_truth.jsonl", dst)
        cfg = json.loads((src / "run_config.json").read_text())
        teams = [("yellow", src / "controller.jsonl", "timeline.jsonl")]
        if blue:
            teams.append(("blue", root / blue, "timeline_blue.jsonl"))
            manifest[name][blue] = sha256(root / blue)
            for out in ("yellow.out", "blue.out", "score.json"):
                p = root / Path(ydir).parent / out
                if p.exists():
                    shutil.copy(p, dst / out)
        for team, log, out in teams:
            rows = timeline(log, dst / out)
            table.append({"run": name, "team": team, "seed": cfg.get("seed"), "blue_controller": "autonomy.program" if blue else "none (idle or scripted)",
                          "release_backoff_m": (cfg.get("plan") or {}).get("release_backoff_m"), **phases(rows)})
    with open(dest / "resultats.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(table[0].keys()))
        w.writeheader()
        w.writerows(table)
    (dest / "sources_sha256.json").write_text(json.dumps(manifest, indent=1))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])

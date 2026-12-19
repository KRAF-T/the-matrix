"""Recalcule les résultats publiés à partir des données légères versionnées et les compare.

Usage, depuis la racine du dépôt (Python ≥ 3.10, sans dépendance hors du dépôt) :
    python3 docs/robot-design-exploration-001/tools/verify_results.py

Contrôles :
1. score de chaque équipe recalculé par `autonomy/scoring.py` (code du dépôt) depuis `gt_final.json`,
   comparé au `score.json` enregistré pendant la série quand il existe ;
2. durées par état recalculées depuis `timeline*.jsonl`, comparées à `resultats.csv` ;
3. agrégats cités dans le dossier (distribution des scores de la série, cycle moyen par pierre).
Code de sortie non nul en cas d'écart.
"""
from __future__ import annotations

import csv
import json
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
DATA = HERE.parent / "donnees"
sys.path.insert(0, str(HERE.parents[2]))          # racine du dépôt, pour `autonomy`
sys.path.insert(0, str(HERE))

from autonomy.scoring import score_both  # noqa: E402
from extract_runs import phases          # noqa: E402

errors = []
rows = list(csv.DictReader(open(DATA / "resultats.csv")))
scores = {}
for run_dir in sorted(p for p in (DATA / "essais").rglob("gt_final.json")):
    d = run_dir.parent
    name = str(d.relative_to(DATA / "essais"))
    both = score_both(json.loads(run_dir.read_text()))
    recorded = json.loads((d / "score.json").read_text()) if (d / "score.json").exists() else None
    for team, tl in (("yellow", "timeline.jsonl"), ("blue", "timeline_blue.jsonl")):
        if not (d / tl).exists():
            continue
        s = both[team]
        scores[(name, team)] = s["total"]
        if recorded and recorded[team]["total"] != s["total"]:
            errors.append(f"{name} {team}: score recalculé {s['total']} ≠ enregistré {recorded[team]['total']}")
        ph = phases([json.loads(l) for l in open(d / tl)])
        row = next(r for r in rows if r["run"] == name and r["team"] == team)
        for k, v in ph.items():
            if str(v) != row[k] and not (v is None and row[k] == ""):
                errors.append(f"{name} {team} {k}: {v} ≠ {row[k]}")
        print(f"{name:18s} {team:6s} score={s['total']:2d} (pierres {s['stones_in_zones']}, murs {s['walls']}, "
              f"arrivée {s['arrival']})  prises {ph['grasp_attempts']} dont échecs {ph['grasp_failures']}  "
              f"état final {ph['final_state']} à {ph['stop_t']}")

series = [v for (n, _), v in scores.items() if n.startswith("series/")]
print("\nSérie m1–m5 (10 matchs-robot) : scores", sorted(series, reverse=True),
      f"moyenne {statistics.mean(series):.1f}, médiane {statistics.median(series)}")
srows = [r for r in rows if r["run"].startswith("series/")]
per_stone = {s: statistics.mean(float(r[f"t_{s}"]) for r in srows) / 3
             for s in ("APPROACH", "ALIGNMENT", "GRASP", "LIFT", "TRANSPORT", "RELEASE")}
print("Durée moyenne par pierre (total moyen / 3) :", {k: round(v, 1) for k, v in per_stone.items()},
      f"cycle ≈ {sum(per_stone.values()):.1f} s")
attempts = sum(int(r["grasp_attempts"]) for r in srows)
failures = sum(int(r["grasp_failures"]) for r in srows)
print(f"Prises : {failures} échecs sur {attempts} tentatives")

expected = {"distribution": sorted([18] * 6 + [13, 13, 10, 6], reverse=True), "attempts": 33, "failures": 4}
if sorted(series, reverse=True) != expected["distribution"]:
    errors.append(f"distribution de la série {sorted(series, reverse=True)} ≠ dossier {expected['distribution']}")
if (attempts, failures) != (expected["attempts"], expected["failures"]):
    errors.append(f"prises {failures}/{attempts} ≠ dossier 4/33")

print("\nOK : résultats conformes au dossier" if not errors else "\nÉCARTS :\n" + "\n".join(errors))
sys.exit(1 if errors else 0)

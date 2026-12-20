# Reproduire les séries V2

Toutes les séries V2 ont tourné sur la révision `549ce45` (fusion des PR #13 à #16), avec des modifications non
commitées. Chaque `manifest.json` donne la révision et les SHA-256 du correctif et des sources. Les contrôles
ci-dessous ont été refaits pour cette PR : chaque `tracked.patch` a le SHA-256 annoncé par son manifeste et
s'applique sans conflit sur `549ce45`.

**Ces séries ne se rejouent pas sur `main` tel quel.** Les fondations consolidées ont changé ensuite `arena.gd`,
`match_bridge.gd`, `autonomy/config.py` et `tests/run_godot_regressions.py` : correctifs de tests, report de
`codex/hardware-lab-main`, correctif de rendu caméra. Pour rejouer une série à l'identique, il faut repartir de
son état d'origine.

## Méthode commune

L'état d'une série = `549ce45` + son `tracked.patch` (fichiers suivis) + les fichiers du laboratoire, non suivis au
moment du run, pris dans `9c7625f` (branche `codex/hardware-lab-v2`) + le dossier `source/` de la série. Ce dossier
restitue les fichiers qui ont changé entre le run et le commit. Depuis la racine de ce dépôt :

```bash
SERIE=hardware_lab/v2_results/<série>
git worktree add --detach ../v2-repro 549ce45
git -C ../v2-repro apply "$PWD/$SERIE/tracked.patch"   # si la série en a un
git -C ../v2-repro checkout 9c7625f -- hardware_lab && git -C ../v2-repro reset -q
cp -R "$SERIE/source/." ../v2-repro/                    # si la série en a un
```

Vérification : la commande suivante ne doit afficher aucune ligne `DIFF`. Elle compare les fichiers aux SHA-256 du
manifeste. Pour les 14 séries, la recette ci-dessus a été vérifiée ainsi, sans aucun écart (144 empreintes au total).

```bash
cd ../v2-repro && python3 -c "import json,hashlib,os,sys;m=json.load(open(sys.argv[1]));s={**(m.get('source_sha256') or {}),**(m['sha256'] if isinstance(m.get('sha256'),dict) else {})};[print('DIFF',f) for f,h in s.items() if not os.path.exists(f) or hashlib.sha256(open(f,'rb').read()).hexdigest()!=h]" "$OLDPWD/$SERIE/manifest.json"
```

Godot 4.7.1 graphique et un environnement Python avec `requirements.txt` sont nécessaires. Le dossier `--out` doit
être nouveau.

## Par série

| Série | Particularités | Commande |
|---|---|---|
| `baseline` | Correctif limité à `tests/run_godot_regressions.py` : `arena.gd`, `autonomy/controller.py` et `match_supervisor.py` sont ceux de `549ce45`, pas de `9c7625f`. | `.venv/bin/python hardware_lab/v2_baseline.py --out runs/baseline --seeds 6 7 8 --profiles nominal stress revd` |
| `localization-recorded` | `v2_record_series.py` et `v2_replay_localization.py` d'avant le commit (dans `source/`). Caméra 5 Hz codée en dur. | `.venv/bin/python hardware_lab/v2_record_series.py --out runs/loc --seeds 6 --profiles nominal stress` |
| `localization-recorded-1hz` | Idem, version avec `--camera-hz`. | `… v2_record_series.py --out runs/loc-1hz --seeds 6 --profiles nominal stress --camera-hz 1` |
| `localization-recorded-5hz-correct` | Idem. | `… v2_record_series.py --out runs/loc-5hz --seeds 6 --profiles nominal stress --camera-hz 5` |
| `localization-stress-5hz` | Idem. | `… v2_record_series.py --out runs/loc-stress --seeds 6 --profiles stress --camera-hz 5` |
| `localization-blue-5hz` | Idem, version avec `--team`. | `… v2_record_series.py --out runs/loc-blue --seeds 6 --profiles nominal stress --camera-hz 5 --team blue` |
| `tfluna-paired` | Fichiers suivis identiques à `9c7625f`. | `.venv/bin/python hardware_lab/v2_tfluna_series.py --out runs/tfluna --seeds 6 7 8 --profiles nominal` |
| `tof-paired` | **`autonomy/controller.py`** (dans `source/`) : version antérieure au mode TF-Luna. Elle interroge les capteurs seulement en `ALIGNMENT`, sous-étape 2. `9c7625f` ajoute la condition `range_mode == 'tof'`, toujours vraie pour cette série (`v2_tof_stack.json` : `range_final_mode = tof`). La logique est donc la même, mais les fichiers diffèrent. `autonomy/config.py` de `9c7625f` enregistre en plus `v2_tfluna_stack`, sans effet ici. | `.venv/bin/python hardware_lab/v2_tof_series.py --out runs/tof --seeds 6 7 8 --profiles nominal` |
| `cadence`, `coverage`, `stack-friction`, `stack-envelope`, `stopping-envelope` | Aucun correctif. Les scripts sont identiques à cette branche quand le manifeste donne leur SHA-256. | `command` du manifeste ; elles tournent aussi sur `main`. |
| `camera-roi` | Le manifeste cite un `pre_port_tracked_patch_sha256`, mais ce correctif n'a pas été archivé : **état exact non reproductible**. `sensor_config-source.json` donne la configuration capteurs utilisée. | `.venv/bin/python hardware_lab/v2_camera_roi.py --out runs/camera-roi --count 5` (approximation sur `9c7625f`) |

Les commandes de match n'étaient pas enregistrées dans les manifestes. Celles ci-dessus sont reconstruites à partir des
graines, profils, équipes et fréquences des manifestes, et des options des scripts archivés. Les scores obtenus
dépendent du rendu et de l'ordonnancement : une relance donne une série comparable, pas identique image par image.

Les enregistrements bruts (`*.jsonl`, `*.sqlite3`, journaux, ~3 Go) ne sont pas dans le dépôt. Les rejouer exige
de relancer la série.

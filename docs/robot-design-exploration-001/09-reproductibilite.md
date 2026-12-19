# 9. Reproductibilité et audit des résultats

Cette page permet à un membre de l'équipe de **vérifier les chiffres du dossier sans le poste d'origine** (§ 9.1), puis de **rejouer les essais** (§ 9.3). Les traces complètes sont dans `runs/`, que `.gitignore` exclut du dépôt ; un extrait léger est versionné dans [`donnees/`](donnees/).

## 9.1 Vérifier les chiffres publiés (2 minutes, sans Godot)

```bash
python3 docs/robot-design-exploration-001/tools/verify_results.py
```

Le script recalcule, avec le code du dépôt (`autonomy/scoring.py`) :
- le score de chaque équipe à partir de l'instantané final de vérité terrain (`gt_final.json`), puis le compare au `score.json` enregistré pendant la série ;
- les durées par état à partir du journal de décisions ;
- les agrégats cités : distribution 18 ×6, 13 ×2, 10, 6 ; moyenne 15,0 ; cycle ≈ 25,8 s par pierre ; 4 échecs sur 33 tentatives de prise.

Résultat obtenu le 19/12/2026 sur la branche `robot-design-exploration-001` : **« OK : résultats conformes au dossier »** (code de sortie 0). Le script n'exige que Python ≥ 3.10 et le dépôt.

## 9.2 Contenu de `donnees/`

| Fichier | Contenu |
|---|---|
| `resultats.csv` | une ligne par match-robot (14) : graine, recul, durée par état, prises, échecs, déposes, arrêts, état final |
| `essais/<essai>/run_config.json`, `sim_config.json` | configuration de stratégie et de simulateur **telle qu'enregistrée par l'essai** |
| `essais/<essai>/summary.json`, `metrics.json` | résumé du contrôleur, métriques d'évaluation |
| `essais/<essai>/timeline*.jsonl` | journal de décisions filtré : transitions, prises, déposes, gardes, routes, arrêts |
| `essais/<essai>/gt_final.json` | vérité terrain complète à 100 s (robots, 30 pierres) |
| `essais/<essai>/gt_1hz.jsonl` | trajectoire à 1 Hz : poses des deux robots, pierres déplacées. Permet de revoir l'effondrement de m1 |
| `essais/series/m*/score.json`, `yellow.out`, `blue.out` | score et sorties console enregistrés pendant la série |
| `sources_sha256.json` | empreintes des fichiers bruts d'origine (`controller.jsonl`, `ground_truth.jsonl`, `godot.log`) dans `runs/` |
| `sources_externes.sha256` | URL et empreintes des documents externes (§ 9.4) |
| `extraits-etude-pince-v3.md` | passages cités de l'étude V3, non publiée (§ 9.4) |

L'extrait est produit depuis `runs/` par `tools/extract_runs.py` (≈ 1,3 Mo contre ≈ 140 Mo de traces). Les enregistrements de capteurs et la vérité terrain à 15 Hz ne sont pas versionnés.

## 9.3 Version du code, environnement et commandes

### Série `m1…m5` (10 matchs-robot, base des statistiques)

| Élément | Valeur | Certitude |
|---|---|---|
| Date | 19/12/2026, 15 h 29 → 15 h 38 (horodatage de `blue.out`) | enregistré |
| Configuration de stratégie | `autonomy/configs/full_match.json` avec `release_backoff_m: 0.20` | **enregistré** dans `run_config.json`. Identique au commit `363d159` |
| Code `autonomy/` | identique à `363d159`, sauf modification non commitée. Les commits qui touchent `autonomy/` après `6e00daf` sont `0194216` (14 h 41) et `d9bec69` (14 h 45), tous deux antérieurs à la série, puis `363d159`, qui ne change que la valeur du recul déjà présente dans la configuration de la série | déduit de l'historique Git |
| Code simulateur `arena.gd` | `d2f97f2` (15 h 23, balayage de rotation soulevé de 2 mm) **ou** sa version annulée par `4f8a2f6` (15 h 39) | **indéterminé** : les traces n'enregistrent ni le hash Git ni l'état de l'arbre de travail |
| Graines | 1 à 5 (`--seed`, transmise au simulateur dans `sim_config.json`) | enregistré |
| Profil | `examples/configs/nominal.json`, sans surcharge | enregistré |
| Environnement | Godot 4.7.1.stable (`godot.log`), macOS 27.2.1, Apple M3 Pro, rendu OpenGL Compatibility ; Python 3.14.7, numpy 2.5.5, opencv 4.14.0 | relevé sur le poste d'origine |

Commandes **reconstituées**. Elles n'ont pas été enregistrées mot pour mot : elles sont déduites des options de `autonomy/run.py` et `autonomy/program.py`, des ports relevés dans `godot.log` (9765 jaune, 9768 bleu) et de l'arborescence produite. Pour une graine N :

```bash
python -m autonomy.run --config autonomy/configs/full_match.json --out runs/series/mN/yellow --seed N --dual-robot --launch-godot --no-record > runs/series/mN/yellow.out
```

Dans un second terminal, une fois le simulateur prêt :

```bash
python -m autonomy.program --team blue --command-port 9767 --camera-port 9768 --config autonomy/configs/full_match.json --log runs/series/mN/blue.jsonl > runs/series/mN/blue.out 2>&1
```

Puis :

```bash
python -m autonomy.scoring runs/series/mN/yellow --both > runs/series/mN/score.json
```

### Autres essais cités

| Essai | Heure | Configuration enregistrée | Lancement |
|---|---|---|---|
| `full22`, `full_dashboard` | 14 h 17, 14 h 19 | `full_match`, recul de 0,30 m, graine 0 | documenté dans `docs/full-match-strategy.md` § 6 : `--no-record --godot-arg=--dual-idle` (et `--dashboard`) ; code ≈ `6e00daf` |
| `full_blue_moving` | 14 h 22 | idem | adversaire scripté, donc probablement sans `--dual-idle`. **Non enregistré** |
| `baseline0` | 13 h 16 | `stage_b` | antérieur à `6e00daf` |

### Rejouer

Les essais **ne sont pas déterministes d'un lancement à l'autre** : l'horloge réelle intervient dans la boucle de commande, et `docs/full-match-strategy.md` le signale. Rejouer la même graine ne redonne pas la même trace. **La reproduction est statistique** : relancer N ≥ 20 graines par condition (protocole S-1 de [06](06-experiences.md)) et comparer les distributions, pas les essais un à un.

### Lacunes à combler (extension X0)

`run_config.json` doit enregistrer : le hash Git et un indicateur d'arbre de travail modifié ; la ligne de commande complète, avec les `--godot-arg` ; la version de Godot ; le programme et la configuration de l'adversaire. Sans ces champs, la version exacte d'un essai ne peut être que reconstituée, comme ici.

## 9.4 Accès de l'équipe aux sources

| Source | Accès | Vérification (19/12/2026) |
|---|---|---|
| Règlement de jeu v1.0, règlement général v1.4 | URL publiques eurobot.org | HTTP 200 ; empreintes identiques à l'archive locale |
| FAQ #4, 12, 36, 78, 96, 106, 143, 198, 229, 281, 335, 365, 374, 406, 412 | `https://www.eurobot.org/faq/<n>/` | HTTP 200 pour les 15 |
| 10 fiches capteurs (Benewake, ST, LDROBOT) | URL publiques des éditeurs (Waveshare pour la STL-19P, copie de revendeur pour la LD06) | HTTP 200 ; empreintes vérifiées par `fetch_sources.sh` |
| Code, traces légères, scripts | ce dépôt (public) | `verify_results.py` OK |
| **Étude pince V3** (`ROBOT-STONE-LIFT-V3`) | **non accessible** : présente seulement sur le poste d'origine, hors dépôt | extraits cités dans `donnees/extraits-etude-pince-v3.md`, avec empreintes |

Pour récupérer et vérifier toutes les sources externes en local :

```bash
sh docs/robot-design-exploration-001/tools/fetch_sources.sh
```

Le script télécharge dans `./sources-externes/`, qui ne doit pas être commité. Il affiche `OK`, `MODIFIÉ` (l'éditeur a changé le document) ou `INACCESSIBLE` pour chaque fichier.

**Pourquoi les PDF ne sont pas versionnés** : le dépôt est public, et les fiches et règlements appartiennent à leurs éditeurs. Le dépôt garde l'URL, la date et l'empreinte, ce qui suffit à prouver que l'on cite la même version. Si un éditeur retire un document, la copie archivée sur le poste d'origine (`CDR_STL/docs/datasheets/`, `CDR_STL/docs/official/`) correspond aux empreintes, et l'équipe peut la partager en privé.

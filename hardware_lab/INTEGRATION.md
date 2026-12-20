# Intégration du Hardware Lab (SIMULATOR-CONSOLIDATION-001)

Ce laboratoire est **expérimental**. Tout ce qu'il ajoute au simulateur est désactivé par défaut et ne sert ni au
match standard ni au score. Aucun résultat ici ne remplace une mesure sur robot ou sur carton réel.

## Provenance

Cette branche part des fondations consolidées (`simulator-consolidation-001` : PR #13 à #16 et correctifs de
tests). Elle rejoue ensuite le travail du laboratoire dans cet ordre :

| Source | Statut | Ce qui est repris |
|---|---|---|
| `codex/hardware-lab-v2` (`9c7625f`) | **Ligne canonique** | Tout le commit, rejoué tel quel. Seul conflit : `tests/run_godot_regressions.py`, où les deux côtés portaient le même correctif `gripper_stack`. |
| `codex/hardware-lab-main` (`fef3361`) | Instantané antérieur | Compteurs de rejet des balises, hauteur `lift_stack` du séquenceur, `collision_ticks` dans la vérité terrain, lancement Godot plus robuste (`autonomy/run.py`), quatre tests Python, et registre des stratégies de première génération. Les zones refondues par V2 (registre de stratégies, interrogation des capteurs, ligne de score du superviseur, surface du SDK) gardent la version V2. |
| `wip-hardware-lab` (`6d993be`) | Instantané antérieur | Rien de plus : son contenu est inclus dans `fef3361` et V2. Sa version de `test_hardware_lab_stack.py` est un sous-ensemble de celle reprise. |
| `codex/hardware-lab-work` (`8addbe5`) | Instantané sur une base ancienne (`6bf140c`) | Rien de plus. Ses fichiers `docs/robot-design-exploration-001/` sont une version antérieure de la PR #12, remplacée dans `main`. |
| `stash-wip-avant-pull-main-19dec` | Stash du 19 décembre | Rien de plus. Les fichiers non suivis du stash sont soit dans cette branche, soit dans `hardware-lab-recovery`. |
| Dossier local `hardware-lab-recovery` (hors git) | Copie de `8addbe5` + résultats | Résultats légers copiés dans [`results/`](results/). Tout son contenu, vidéo comprise, est aussi conservé dans `8addbe5` et dans le stash. |
| Dossier local `hardware-lab-v2/hardware_lab/v2_results` (hors git, 3 Go) | Résultats V2 | Rapports, manifestes, résumés, correctifs suivis (`tracked.patch`) et sources archivées (< 64 ko) copiés dans [`v2_results/`](v2_results/). Les enregistrements (`*.jsonl`, `*.sqlite3`, journaux) restent hors dépôt. |

Les branches sources ne sont pas supprimées.

### Rapports introuvables

Le README et [`design_recommendations.md`](design_recommendations.md) renvoyaient à sept rapports d'un ancien dossier
`hardware-lab-main/hardware_lab/results` (~835 Mo, cité dans [`v2_results/inventaire.md`](v2_results/inventaire.md)).
Ce dossier n'existe plus sur le poste, et aucune branche ne contient ces fichiers :
`results/rapport-comparatif.md`, `results/closed-loop-report.md`, `results/rendered-camera/rapport.md`,
`results/rendered-imu/rapport.md`, `results/rendered-mecanum/rapport.md`, `results/rendered-physical/rapport.md`,
`results/dual-active-evaluated/rapport.md`. Les liens ont été retirés : les deux documents citent désormais
ces rapports par leur chemin, signalés comme introuvables, et leurs conclusions et chiffres sont marqués non vérifiés.
Ils sont conservés pour mémoire et ne doivent pas servir de base de décision. Il faut les régénérer ou en retrouver
une copie.

## Ce qui reste optionnel

- Pinces : `--experimental-guided-gripper[=yellow|blue]`, `--experimental-stack-gripper[=yellow|blue]`. Sans option,
  `arena.gd` crée la pince standard pour les deux robots.
- Capteurs de portée, de profondeur et de contact : `--experimental-range-sensors` et la section
  `simulation.experimental_hardware` de la configuration. Chaque équipe a sa propre banque. `calibrations` ne
  renvoie que la configuration de sa propre équipe, et `hardware_samples` ne sert que la banque du demandeur.
- Commande `lift_stack` : refusée si la pince standard est active.
- Compteurs `collision_ticks` et trace `evaluation_trace` : seulement avec `--evaluation`, jamais transmis au
  contrôleur.
- Stratégies du laboratoire : uniquement si `strategy_class` les nomme (`v2_*`, `*_experimental`).

## Limites

Voir [`v2_results/inventaire.md`](v2_results/inventaire.md) et
[`v2_results/recherche-et-decision.md`](v2_results/recherche-et-decision.md). En résumé :

- La pince de pile est cinématique : ni effort de serrage, ni écrasement du carton, ni basculement réaliste.
- Le TF-Luna simulé de première génération acceptait 2 cm ; le capteur réel commence à 0,2 m.
- Le VL53L8CX est un lancer de rayons par zone, sans histogramme, surfaces mixtes ni interférences.
- Le profil Rev D repose sur des dimensions, une masse et des paramètres en partie estimés.
- Aucune validation mécanique réelle n'a été faite. Ce n'est pas un prérequis pour intégrer ce laboratoire, mais
  aucune conclusion de conception ne doit en sortir sans essai physique.

## Reproduire

Depuis la racine du dépôt, avec Godot 4.7.1 et l'environnement Python de `requirements.txt` :

```bash
python3 -m unittest discover -s tests/python
python3 tests/run_godot_regressions.py
godot --headless --path . --script res://hardware_lab/v2_sensor_cadence_test.gd
godot --headless --path . --fixed-fps 120 --script res://hardware_lab/v2_coverage.gd
godot --headless --path . --fixed-fps 120 --script res://hardware_lab/v2_stack_friction.gd -- --physics
python3 hardware_lab/v2_stack_envelope.py --out /tmp/stack-envelope
python3 hardware_lab/v2_stop_envelope.py --out /tmp/stopping-envelope
```

Les séries V2 ne se rejouent pas telles quelles sur cette branche : elles ont tourné sur `549ce45` avec des
modifications non commitées. La recette exacte, vérifiée sur les 14 séries par les SHA-256 des manifestes, et les
écarts série par série (notamment `autonomy/controller.py` pour `tof-paired`, et `camera-roi` dont le correctif n'a
pas été archivé) sont dans [`v2_results/REPRODUIRE.md`](v2_results/REPRODUIRE.md).

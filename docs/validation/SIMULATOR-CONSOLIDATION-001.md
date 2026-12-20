# SIMULATOR-CONSOLIDATION-001 — Consolidation des fondations du simulateur

Objectif : remettre dans `main` une base stable et testée à partir des PR ouvertes #13 à #16, sans nouveau chantier
fonctionnel. Le Hardware Lab est préparé dans une PR distincte. Tout est mesuré en simulation (Godot 4.7.1, macOS,
MacBook M3 Pro). **Rien ici ne valide le robot réel.**

## 1. Inventaire

| Branche | Base | Contenu propre | Statut |
|---|---|---|---|
| `revd-drivetrain-001` (PR #13) | `e56cbcf` | Modèle d'efforts Rev D (`revd_drivetrain.gd`, profil `revd`), gabarit configurable du robot bleu | Intégrée |
| `audit-mecanum-imu-odometry-001` (PR #14) | `e56cbcf` | Rapport d'audit Mecanum, IMU, odométrie | Intégrée ; ses recommandations de test sont appliquées ici |
| `fast-stack-match` (PR #15) | `e56cbcf` | Stratégie « pile entière » à 1,2 m/s, option `carry_stack` de la pince | Intégrée (via #16) |
| `control-loop-stability-001` (PR #16) | `fast-stack-match` | File de mouvements synchronisée sur la physique, découplage du rendu, contrôleur de pose robuste, bancs | Intégrée |
| `codex/hardware-lab-v2` | `e56cbcf` | Fusion locale des quatre PR (`549ce45`), puis le laboratoire V2 (`9c7625f`) | Fusion réutilisée pour les fondations ; laboratoire canonique pour la PR Hardware Lab |
| `codex/hardware-lab-main` | `e56cbcf` | Instantané antérieur du laboratoire | Travail unique reporté dans la PR Hardware Lab ; branche conservée |
| `codex/hardware-lab-work` | `6bf140c` | Instantané plus ancien du laboratoire + ancienne version des docs PR #12 | Redondant (contenu inclus ailleurs, docs obsolètes) ; branche conservée |
| `wip-hardware-lab` | `e56cbcf` | Instantané intermédiaire du laboratoire | Redondant ; branche conservée |
| `stash-wip-avant-pull-main-19dec` | `6bf140c` | Stash du 19 décembre (dont résultats du laboratoire) | Redondant : tout est dans la PR Hardware Lab ou dans `8addbe5` ; branche conservée |

Les trois instantanés WIP datent du 20 décembre entre 11 h 45 min 03 s et 11 h 45 min 09 s : ce sont des sauvegardes
de trois arbres de travail, pas une suite de commits. Le détail fichier par fichier est dans
`hardware_lab/INTEGRATION.md` de la PR Hardware Lab.

## 2. Fusion et conflits

La fusion `549ce45` de `codex/hardware-lab-v2` est réutilisée telle quelle : elle conserve les historiques des
quatre PR (`f21bbdc` fusionne #13 dans #16, `549ce45` y ajoute #14).

| Conflit | Résolution | Vérification |
|---|---|---|
| `tests/run_godot_regressions.py`, liste des tests à deux robots | Union des deux listes (`bridge_motion_queue` de #16, `revd_dual_geometry` de #13) | Rejouée à l'identique ; les deux tests passent |
| `arena.gd`, fusion automatique | Sélection du modèle `revd` (#13) et `observe_body_velocity` après collision (#13) à côté de la file de mouvements (#16) | `revd_drivetrain` expose `configure`, `advance`, `resolve_obstruction`, `observe_body_velocity` et `config`, seuls appels faits par l'arène |

Compatibilités vérifiées :

- **Dimensions.** Le gabarit du robot bleu suit `chassis_dimensions_godot_m` (corrige le premier constat de l'audit).
  L'odométrie lit rayon et bras de levier dans la configuration du simulateur. L'empreinte utilisée par le score
  (`autonomy/field.py`, pince ouverte comprise, ±0,178 m latéralement, 0,15 m en arrière) contient le châssis Rev D
  0,30 × 0,30 m comme le châssis nominal 0,28 × 0,30 m. La zone d'arrêt LiDAR (demi-largeur 0,18 m) aussi.
- **Limites de vitesse et de rotation.** `robot_max_speed_m_s` et `robot_max_turn_rad_s` sont lues au même endroit
  par le simulateur et le contrôleur (`autonomy/config.apply_bridge_limits`). Le modèle Rev D ignore
  `max_wheel_rad_s` : sa vitesse vient du moteur (290 tr/min/V × 12 V / 4 ≈ 91 rad/s, soit 2,7 m/s à la roue).
- **Écart restant.** Le contrôleur de pose suppose un bras de levier `wheel_lever_m = 0,2135 m` pour estimer la
  saturation Mecanum ; Rev D a 0,235 m. Effet limité à l'estimation de saturation en rotation combinée, non corrigé ici.

## 3. Régressions corrigées

| Échec | Cause | Correctif |
|---|---|---|
| Godot `gripper_stack` | Lancé par `run_godot_regressions.py` en mode `--sensor-foundations`, où l'arène ne fait aucun pas physique avant le départ du match : la pince n'avance jamais. Le test et `docs/stack-match-strategy.md` le prévoient en `--physics`. | Classé dans les tests `--physics`. Toutes ses assertions restent. Le transport de pile en mode capteurs est couvert par les matchs miroir. |
| Reprise d'adhérence (`validation/dynamics_scenarios.gd`) | `drivetrain.configure()` copie la configuration : vider `cfg.surface_zones` au pas 90 n'avait aucun effet. Avant : traction finale 0,35. | Modification de la configuration active. Traction finale 1,0 sur `ideal`, `nominal`, `stress` et `revd` ; `validation/check_dynamics.py` passe. |
| Poussée Mecanum (`tests/mecanum.gd`) | La pierre mesurée n'était pas la première touchée (audit). Le test passe ici mais dépend de l'ordre de la scène. | Ajout de l'essai isolé décrit par l'audit : cible seule au repos, adversaire sans collision, déplacement vérifié dans le sens commandé, pas d'enfoncement dans le plateau. L'essai d'origine est conservé. |
| `test_barrier_disconnect_and_permissions` | Depuis `d9bec69`, la sonde d'évaluation (outil de développement, uniquement avec `--evaluation`, jamais passé par le superviseur de match) reste lisible côté jaune en mode deux robots. Le test datait d'avant. | Le test vérifie la règle actuelle : évaluation lisible côté jaune avec `--evaluation`, aucun canal de débogage côté bleu, ni vérité caméra ni contrôle d'enregistrement côté jaune. |
| `test_two_processes` | Le programme de démarrage est devenu une suite de vérifications (~15 s, `1c90c74`) qui ne journalise plus `state=STOP`, et Godot headless ne rend aucune image. | Variante headless : toutes les vérifications hors caméras doivent passer, et seules les deux caméras échouent (« no sample received »). Variante graphique (`RUN_CAMERA_GRAPHICAL=1`) : tout doit passer. |
| `test_two_starter_programs_use_assigned_ports` | Même changement de programme de démarrage ; l'échéance murale de 4 s est plus courte que sa suite. | Vérifie que les deux programmes se connectent sur leurs ports et démarrent leur première phase avant l'échéance ; les vérifications d'enregistrement restent. |

Aucune assertion n'a été retirée sans être remplacée par une vérification du comportement actuel.

### Régression supplémentaire découverte pendant la consolidation

| Échec | Cause | Correctif |
|---|---|---|
| `test_dual_team_isolation` (première image `central` identique pour les deux équipes) et `test_camera_motion_integration` (image 16 MP en mouvement : erreur moyenne 15,6 px, seuil 4) en mode graphique | Introduit par `53d5d36` (PR #16), qui active `isolate_camera_draws` par défaut ; les deux tests passent sur `main` et sur `efc3725`. Désactiver le viewport racine pendant le rendu forcé empêchait aussi le rendu des viewports caméra : l'image lue était celle de la capture précédente (première image vide, puis un rendu de fenêtre de retard sur la pose d'acquisition). | Le rendu forcé coupe les mises à jour de la fenêtre (`VIEWPORT_UPDATE_DISABLED`, puis retour au mode par défaut « si visible ») au lieu de la désactiver. Les quatre tests caméra graphiques passent. La cadence est inchangée : 29,9 rendus forcés/s, ~250 images/s, boucle à 39 Hz. |

Cette régression n'apparaissait pas dans les rapports précédents : les suites graphiques (`RUN_CAMERA_GRAPHICAL=1`)
n'y avaient pas été relancées.

## 4. Validation de la version intégrée

### Suites de tests (checkout propre du commit final)

Checkout propre (`git clone`) de la branche, Godot 4.7.1, Python 3.14, OpenCV 4.14, NumPy 2.5. Avant consolidation, la même suite d'intégration donnait 3 échecs, puis 2 échecs graphiques après les premiers correctifs.

| Suite | Commande | Résultat |
|---|---|---|
| Godot | `python3 tests/run_godot_regressions.py` | **62 / 62** (dont les 3 tests graphiques, avec affichage) |
| Python, unitaire | `python3 -m unittest discover -s tests/python` | **146 tests OK**, 38 ignorés (intégration non demandée) |
| Python, intégration Godot + caméras graphiques + enregistrement | `RUN_GODOT_INTEGRATION=1 RUN_CAMERA_GRAPHICAL=1 RUN_RECORDING_INTEGRATION=1 RUN_RECORDING_GRAPHICAL=1 MATCH_CAPTURE_GRAPHICAL=1 python3 -m unittest discover -s tests/python` | **146 tests OK**, 1 ignoré (`test_recorded_session` : demande `AUTONOMY_REPLAY_SESSION`) |
| Scénarios dynamiques, 4 profils | `validation/dynamics_scenarios.gd` puis `validation/check_dynamics.py` (commande dans `docs/dynamics-validation.md`, profils `ideal nominal stress revd`) | Relations physiques vérifiées pour tous les profils ; reprise d'adhérence à 1,0 en fin d'essai |

### Points de validation demandés

| Point | Preuve |
|---|---|
| Match avec deux programmes indépendants | 5 + 2 + 1 matchs miroir supervisés (deux processus `autonomy.program`, un par équipe) ; `test_two_processes` (headless et graphique) |
| Six caméras actives et dashboard | Matchs avec `central_camera_owner: per_team` (robot, latérale, centrale × 2 équipes), fenêtre graphique et `dashboard: true` ; `test_dual_team_isolation` et `test_dual_camera_graphical` vérifient les flux propres à chaque équipe |
| Isolation des capteurs et actionneurs | `test_dual_team_isolation`, `test_dual_lifecycle_integration` (aucun canal de débogage côté bleu, configuration expérimentale de l'autre équipe masquée) |
| Arrêt sur déconnexion | `test_dual_lifecycle_integration` (une déconnexion vide la file et arrête le robot), `test_controller_failure_stops_other_process` |
| Profil nominal et vrai profil Rev D dans Godot | `revd_drivetrain`, `revd_integration`, `revd_dual_geometry` ; scénarios dynamiques sur `revd` ; 3 matchs miroir complets avec `examples/configs/stack-fast-mirror-revd.json` (2 avant le correctif caméra, 1 sur la version finale) : 42–42 à chaque fois |
| Transport de piles et score final | `gripper_stack` ; stratégie pile entière dans tous les matchs ; score final calculé par le superviseur à chaque match |
| Absence d'oscillations persistantes | 0 inversion de commande en translation et en rotation, pour chaque robot et chaque match (nominal et Rev D) |
| Au moins cinq matchs miroir nominaux | 5 sur la version finale (et 5 avant le correctif caméra) |
| Enregistrement et relecture des capteurs | Suites `RUN_RECORDING_INTEGRATION`, `RUN_RECORDING_GRAPHICAL`, `MATCH_CAPTURE_GRAPHICAL` ; `test_autonomy_replay` |

### Matchs miroir comparés à CONTROL-LOOP-STABILITY-001

Même stratégie (`autonomy/configs/stack_fast.json`), même configuration (`examples/configs/stack-fast-mirror-nominal.json`),
même machine. CLS-001 « après » = ses 5 matchs publiés.

| | CLS-001 après (5) | Consolidé, avant correctif caméra (5) | Consolidé final (5) | Rev D (2 avant correctif caméra + 1 final) |
|---|---|---|---|---|
| Scores jaune–bleu | 42–42, 42–42, 42–37, 42–29, 42–42 | 42–42, 42–29, 42–42, 42–34, 42–42 | 42–29, 42–42, 42–42, 42–42, 42–42 | 42–42, 42–42, 42–42 |
| Score moyen par robot | 40,6 | 39,9 | 40,7 | 42,0 |
| Boucle réelle p50 / p95 / p99 (jaune) | 22,7 / 24,6 / 26,4 ms (44 Hz) | 25,4 / 29,0 / 29,5 ms (39,5 Hz) | 26,0 / 29,0 / 29,4 ms (39,2 Hz) | 23,1 ms p50 (43 Hz) |
| Boucle simulée p95 | 33,3 ms | 33,3 ms | 33,3 ms | — |
| RTT p50 / p95 (jaune) | 5,7 / 15,9 ms | 3,3 / 11,5 ms | 3,4 / 14,5 ms | — |
| Âge de la pose p50 / p95 | 25 / 50 ms | 16,7 / 41,7 ms | 16,7 / 33–37,5 ms | — |
| Inversions de commande par robot et par match | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Temps simulé / réel | 1,00 | 1,00 | 1,00 | 1,00 |
| Rendus forcés / s | 30,2 | 29,9 | 29,9 | — |

La boucle tourne à ~39 Hz au lieu de 44 Hz, au-dessus de l'objectif de 30 Hz. La période simulée p95 est identique.
L'écart vient du temps réel par tour (le `sleep` de fin de tour dépasse ; voir l'hypothèse du GIL dans CLS-001),
pas du simulateur : le RTT et l'âge de la pose sont meilleurs. Il n'a pas été analysé plus loin. Les pertes du
robot bleu (29, 34) restent les nudges de prise liés à la localisation, déjà décrits dans CLS-001 § 7.

Commandes :

```bash
.venv/bin/python validation/control_loop_matches.py --label final-mirror --runs 5
.venv/bin/python validation/control_loop_matches.py --label final-revd --runs 3 --sensor-config examples/configs/stack-fast-mirror-revd.json
.venv/bin/python validation/control_loop_compare.py final-mirror final-revd
```

## 5. Problèmes résiduels

- **Asymétrie de localisation bleu / jaune** (CLS-001 § 7) : corrections LiDAR du bleu p95 ≈ 56 mm contre ≈ 40 mm
  pour le jaune ; c'est la cause des matchs bleus à 29 et 34 points.
- **Bras de levier du contrôleur** : `wheel_lever_m = 0,2135 m` codé en dur, contre 0,235 m pour Rev D.
- **Boucle à 39 Hz au lieu de 44 Hz** sur cette machine, cause non établie.
- **Rapport CLS-001** : l'affirmation « contenu des images identique » d'E2 était fausse ; une note de correction
  y renvoie ici. Ses mesures de cadence restent valables.
- **Aucune validation sur robot réel.**

## 6. Référence

La nouvelle référence est le commit de fusion de cette branche dans `main` ; son contenu est celui du dernier
commit de `simulator-consolidation-001`, validé ci-dessus. Les branches `revd-drivetrain-001`,
`audit-mecanum-imu-odometry-001`, `fast-stack-match` et `control-loop-stability-001` y sont entièrement contenues.

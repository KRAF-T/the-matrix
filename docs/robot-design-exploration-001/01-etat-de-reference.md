# 1. État de référence du robot et du simulateur

Relevé du dépôt au 19 décembre 2026, au commit `363d159` (base de cette branche, identique à `main`). Les chiffres mesurés se vérifient avec `tools/verify_results.py` (voir [09](09-reproductibilite.md)).
Chaque valeur est marquée : **[code]** constante lue dans le simulateur, **[mesuré-sim]** obtenue à partir des traces de `runs/`, **[étude]** issue des études mécaniques de `../ROBOT-STONE-LIFT-V3`, **[hyp]** hypothèse de ce dossier. Aucune valeur n'est une mesure sur le robot physique.

## 1.1 Géométrie simulée

| Élément | Valeur | Source |
|---|---|---|
| Châssis | boîte 280 (largeur) × 300 (longueur) × 220 mm, périmètre 1 160 mm | [code] `sensor_config.json` `chassis_dimensions_godot_m`, `arena.gd` `build_robot` |
| Hauteur totale (caméra comprise) | 240 mm ; mât de balise jusqu'à 430 mm + plaque ArUco 20 mm | [code] README, `arena.gd` `build_mast` |
| Roues | 4 Mecanum, rayon 42 mm, demi-voie 121,5 mm, demi-empattement 92 mm | [code] `sensor_config.json` |
| Pince (modèle V3 REV4 simplifié) | mors de 12 × 45 × 140 mm, demi-ouverture 163 mm (approche) / 160 mm (contact), centre de pierre 250 mm devant le centre du robot | [code] `gripper.gd` |
| Niveaux de prise | centres à 55, 165, 275 mm ; dégagement à 282,5 mm | [code] `gripper.gd` |
| Pierre | 320 × 110 × 110 mm, 90 g | [code] `arena.gd`, règlement § G.2 |

### Périmètre : écart important entre modèle simulé et étude mécanique

Le modèle simulé garde les mors en permanence à ±163 mm, hors de la largeur du châssis. Le périmètre de l'enveloppe convexe calculé à partir des constantes du simulateur (script de ce dossier, voir § 1.8) vaut :

| État simulé | Périmètre convexe | Limite (règlement général § F.3) |
|---|---|---|
| Châssis seul | 1 160 mm | 1 200 mm au départ |
| Pince ouverte (départ) | **≈ 1 521 mm** | 1 200 mm au départ |
| Pince fermée + pierre | **≈ 1 526 mm** | 1 400 mm en match |
| Demi-ouverture portée à 180 mm | ≈ 1 560 mm | — |

L'étude mécanique V3 (`ROBOT-STONE-LIFT-V3/CONCEPTION/INTEGRATION_TRANSMISSIONS.md`) prévoit au contraire des mors rentrés à ±120 mm au départ et une base de 285 × 285 mm. Elle calcule sur les volumes nominaux **1 183,6 mm au départ, 1 251,6 mm pince ouverte et 1 397,5 mm avec pierre**, soit 2,5 mm de marge sous 1 400 mm. Elle signale elle-même que ces valeurs omettent fils, vis et supports.

Conséquences pour l'étude :
- Le simulateur ne représente ni la rentrée des mors, ni la base de 285 mm. Il ne peut donc pas servir à vérifier la conformité dimensionnelle.
- Avec une pierre tenue, le robot réel est **déjà au bord de la limite de 1 400 mm**, si la pierre compte dans le périmètre (point réglementaire ouvert, voir [02](02-reglement-homologation.md)). Toute architecture qui élargit l'emprise au sol, par exemple deux pierres côte à côte ou une ouverture plus large, est probablement exclue. Un stockage **vertical**, à la même emprise, ne l'aggrave pas.

## 1.2 Mobilité

| Paramètre | Valeur | Source |
|---|---|---|
| Vitesse maximale simulée | 0,35 m/s ; rotation 1,6 rad/s | [code] `arena.gd` `ROBOT_SPEED`, `ROBOT_TURN_RATE` |
| Vitesse maximale utilisée par le contrôleur | 0,30 m/s ; 1,2 rad/s | [code] `autonomy/control.py` |
| Accélération / décélération roue (profil nominal) | 70 / 95 rad/s², soit ≈ 2,9 / 4,0 m/s² au sol ; × 0,8 avec charge | [code] `dynamics_profiles.json` |
| Profil stress | 30 / 50 rad/s² (≈ 1,3 / 2,1 m/s²), × 0,65 avec charge ; glissements 15 % / 35 % / 10 % | [code] |
| Retard moteur | 25 ms (nominal), 50 ms (stress) | [code] |
| Ce qui n'est pas modélisé | masse du robot, couple moteur, rouleaux Mecanum, transfert de charge, basculement | README |

Les valeurs de mobilité sont toutes provisoires (`"provenance": "All values are provisional simulation assumptions"`).

## 1.3 Actionneur de manipulation

- **Commandes disponibles** : `level1/2/3`, `lift`, `open`, `close` (`match_api`, `match_sdk`). Il n'existe pas d'autre actionneur.
- **Vitesses** [code] : levage 0,10 m/s (55 → 282,5 mm en 2,3 s) ; mors 0,06 m/s. L'étude V3 donne pour la course de 225 mm un temps idéal de 3,38 s à vide à 100 tr/min, que l'étude elle-même refuse d'utiliser comme temps de cycle.
- **Saisie** : la pierre est attachée cinématiquement si son centre est à ±3 mm latéralement, ±18 mm en profondeur et ±8 mm en hauteur, avec une orientation à ±5,7° (`dot ≥ 0,995`) [code, `gripper.gd` `try_grasp`]. Ces tolérances sont **codées en dur** et indépendantes de l'ouverture configurée. Les efforts de serrage, les ressorts, le frottement des patins et la déformation du carton ne sont pas simulés.
- **Une seule pierre** : `try_grasp` sélectionne un seul corps rigide. Le modèle ne sait pas tenir une pile ni plusieurs pierres.
- **Retour d'état** : `holding` est un capteur parfait dans le simulateur. Sur le robot physique, il faudra un capteur d'effort, de courant ou de présence.
- **Contraintes observées** : mors levés, la rotation balaie un disque d'environ 0,34 m de rayon. La stratégie choisit donc des points de rotation spécifiques et ne descend la pince qu'après la rotation (`docs/full-match-strategy.md`).

## 1.4 Capteurs disponibles dans les programmes

| Capteur | Simulation | Remarques |
|---|---|---|
| LiDAR rotatif (modèle LD06) | 450 points/tour, 10 Hz, 4 500 mesures/s, 0,02–12 m, plan à **390 mm**, profils ideal/nominal/stress | Lancer de rayons sur des boîtes déclarées. Pas de divergence ni de multi-échos. Matériaux : coefficient de réflectivité illustratif |
| Caméra embarquée | 640 × 360 (configurable), 30 Hz ; montée à 226 mm, visée à 0,95 m devant | Détection ArUco 13 des pierres |
| Caméras fixes | centrale (deux montages), latérale | Le dispositif déporté est autorisé (§ G.4). Ce n'est pas un capteur embarqué |
| IMU 6 axes | 100 Hz, biais, bruit et latence paramétrés | Montage idéalisé à l'origine |
| Codeurs | 4 × 1 024 points/tour, 100 Hz | Glissement modélisé par profil |
| Retour pince | état et hauteur parfaits | — |

**Champ observable du LiDAR** [code `lidar.gd`, `arena.gd`] : le plan à 390 mm passe au-dessus des bordures (70 mm) et des piles de pierres (330 mm). Le seul obstacle mobile déclaré au LiDAR est le **mât adverse** (proxy de 70 × 175 × 70 mm entre 255 et 430 mm). Le corps du robot adverse, haut de 220 mm, n'est pas une cible LiDAR. Les PAMI n'existent pas dans le simulateur. Un mât de 70 mm à une distance *d* reçoit environ 5/*d* points par tour (*d* en m) : ≈ 5 points à 1 m, ≈ 2,5 à 2 m, < 2 au-delà de 2,5 m. Or le filtrage exige 2 points par amas (`min_cluster_points`), confirmés sur 2 tours.

## 1.5 Limites du modèle de contacts et d'obstacles

- Les collisions du robot sont limitées au plan de la table. La poussée des pierres est approximative : force de 12 N supposée, masse du robot non modélisée.
- Le robot adverse suit une trajectoire scriptée ou joue la même stratégie en miroir. Il n'existe pas d'adversaire agressif ou opportuniste.
- Pas de PAMI, de Graal ni de boulets. La pince ne permet ni tour ni porte.
- Pas de compteur de collisions dans les métriques actuelles.

## 1.6 Stratégies existantes

| Programme | Contenu | Résultat documenté |
|---|---|---|
| `match_base.py` | reste dans la zone | 10 pts visés. Ne satisfait pas l'homologation dynamique (§ I.3.b) |
| `match_actif.py` | 1 pierre, pose exacte du simulateur | démonstration, pas d'autonomie |
| `autonomy` `stage_b` (référence) | 1 pierre vers le mur central, perception seule | 11 pts, 43 s (`runs/baseline0`) |
| `autonomy` `full_match` | mur de 3 pierres dans `wall_diag_back` depuis `q_-0.465_back`, retour | 18 pts dans les meilleurs essais (voir § 1.7) |

## 1.7 Chronologie mesurée d'un match représentatif

**Note** : le dossier `runs/` est ignoré par git (`.gitignore`). Un extrait léger des traces citées est versionné dans [`donnees/`](donnees/), et les chiffres de cette section se recalculent avec `python3 docs/robot-design-exploration-001/tools/verify_results.py`.

**Données utilisées** : la série `runs/series/m1…m5` (graines 1 à 5, deux robots actifs jouant la même stratégie en miroir, profil `nominal`), soit **10 matchs-robot**. Elle a été lancée entre 15 h 29 et 15 h 38, **avec le recul de 0,20 m** (`release_backoff_m: 0.2` dans chaque `run_config.json`). Ce réglage n'a été commité qu'ensuite, dans `363d159` (15 h 39) : la stratégie évaluée est donc celle de `363d159`. Seul l'état de `arena.gd` reste incertain (soulèvement de 2 mm de `d2f97f2`, actif ou déjà annulé). Voir [09](09-reproductibilite.md#93-version-du-code-environnement-et-commandes). Les essais `full1…full22` sont des itérations de mise au point, avec du code qui change d'un essai à l'autre : ils ne forment pas un échantillon.

### Scores (recalculés par `autonomy/scoring.py`, score partiel)

| Essai | Jaune | Bleu |
|---|---|---|
| m1 | 6 (1 pierre, arrivée partielle) | 10 (0 pierre, arrivée complète) |
| m2 | 13 (mur, arrivée partielle) | 18 |
| m3 | 13 (mur, arrivée partielle) | 18 |
| m4 | 18 | 18 |
| m5 | 18 | 18 |

Sur 10 matchs-robot : 18 points dans 6 cas, 13 dans 2, 10 dans 1 et 6 dans 1 (moyenne 15,0, médiane 18). **Un essai à 18 points n'est donc pas un résultat reproductible.** Avec un adversaire scripté mobile (`runs/full_blue_moving`, essai unique), le robot reste bloqué 8 s derrière une piste LiDAR, abandonne la tâche et marque 10 points.

### Causes des pertes (lecture des journaux et de la vérité terrain)

| Essai | Perte | Cause observée |
|---|---|---|
| m1 jaune | −12 | à 80–85 s, après la 3ᵉ dépose, le robot renverse les 2 pierres du haut de son propre mur pendant le recul et la rotation. Retour lent ; arrêt à 98 s partiellement en zone |
| m1 bleu | −8 | 3ᵉ prise ratée deux fois (`aucune pierre alignée`, puis `mors bloqués`), alignement jusqu'à 90 s. Pendant le retour (90–95 s), le robot pousse sa pile de 2 pierres hors de la zone |
| m2 et m3 jaune | −5 | une prise ratée en début de match (~10 s perdues). 3ᵉ dépose à 88 s ; retour non terminé à 98 s (arrivée partielle) |
| full_blue_moving | −8 | blocage de 8 s sur une piste LiDAR, puis abandon de toute la tâche (politique « blocage > 8 s → retour ») |

L'effondrement de m1 jaune s'est produit **avec** le recul de 0,20 m : ce réglage ne le corrige pas. La garde de temps qui autorise la 3ᵉ pierre ne réserve pas assez de temps pour le retour (≈ 10 s mesurées).

### Budget par étape (moyenne des 10 matchs-robot, en secondes de match)

| Étape | Total moyen / match | Par pierre | Commentaire |
|---|---|---|---|
| Init + sortie de zone | 1,3 | — | |
| Sélection de cible (trajet + observation) | 5,3 | — | |
| Approche | 15,2 | 5,1 | très régulier |
| **Alignement** | **24,7** (18,3–37,6) | **8,2** | poste le plus long et le plus variable : tolérance latérale de 2,5 mm |
| Prise (dont reprises) | 2,9 (0,3–6,3) | 1,0 | 4 échecs sur 33 tentatives de prise |
| Levage | 3,4 | 1,1 | |
| **Transport** | **19,1** | **6,4** | pour 0,19 m de distance : recul de 0,40 m, rotation de 135° en un point dégagé, approche de dépose |
| Dépose | 12,4 | 4,1 | dont attente fixe de 1,3 s à l'ouverture et descente |
| Retour | 8–11 (jusqu'à 17 si gêné) | — | contournement du mur construit |
| Attente / évitement | 0 | — | aucun arrêt d'évitement dans la série : les adversaires restent dans leur moitié |

**Cycle mesuré par pierre : ≈ 26 s**, dont seulement 2 à 3 s de déplacement utile. 3 pierres consomment donc ≈ 78 s : il reste ≈ 15 s pour le départ et le retour, et aucune marge pour une prise ratée. C'est la principale limitation de score : **le temps passé autour de la pierre, pas la distance**.

## 1.8 Instrumentation existante et manquante

Disponible : `controller.jsonl` (transitions, résultats de prise, déposes, gardes de temps, pistes LiDAR), `evaluation/ground_truth.jsonl` (poses et pierres), `metrics.json` (erreurs de localisation), `autonomy.timeline`, `autonomy.scoring`.

Manquant pour une analyse rigoureuse :
1. **Compteur de contacts** robot ↔ pierres/constructions/adversaire, avec horodatage. C'est la cause de 2 des 4 pertes, détectées ici à la main.
2. **Score en fonction du temps** : il permettrait de voir quand une construction est détruite.
3. Découpage du transport en sous-étapes (recul, rotation, approche, descente).
4. Temps passé en arrêt d'évitement et distance minimale à l'adversaire.
5. Périmètre et hauteur instantanés (enveloppe convexe réelle, mors rentrés ou non).
6. Lancement en série reproductible : script `--seeds 1..N` qui produit un tableau agrégé.

Scripts d'analyse utilisés pour ce dossier : `tools/phases.py` (durées par état) et `tools/perimeter.py` (enveloppe convexe), dans ce dossier.

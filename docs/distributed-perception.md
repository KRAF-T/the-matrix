# Perception distribuée des balises (DISTRIBUTED-PERCEPTION-001)

Pendant un match, les caméras fixes n'envoient plus leurs images au robot. Chaque balise dispose de son
propre calculateur (prévu : un Raspberry Pi). Ce calculateur analyse les images de sa caméra et transmet au
robot de son équipe des **observations horodatées** : identité, type, position, orientation, incertitude et
validité. Le code de match ne reçoit plus que ces observations. Il les fusionne avec ses capteurs embarqués
(codeurs, gyroscope, lidar, caméra embarquée).

Ce document décrit les interfaces à respecter pour porter les balises sur Raspberry Pi sans réécrire le code
de match. Les mesures sont dans le [rapport de validation](validation/DISTRIBUTED-PERCEPTION-001.md).

> **Aucune performance n'est validée sur Raspberry Pi.** Les temps de traitement indiqués ont été mesurés sur
> le Mac de développement. Le scénario « calculateur lent » applique un facteur ×6 supposé, pas une mesure. Un
> banc matériel reste à faire (§ 8).

## 1. Architecture

```
               Simulateur Godot (rendu réel des caméras)
   ┌──────────────────────┬──────────────────────┬───────────────────────────┐
   │ port balise central  │ port balise lateral  │ flux robot (robot, lidar, │
   │ (jeton de l'équipe)  │ (jeton de l'équipe)  │ IMU, codeurs)             │
   └──────────┬───────────┴──────────┬───────────┴─────────────┬─────────────┘
              │ JPEG (« câble caméra ») │                       │
      ┌───────▼────────┐      ┌───────▼────────┐               │
      │ beacons.node   │      │ beacons.node   │  1 processus  │
      │ (≙ Pi central) │      │ (≙ Pi lateral) │  par balise   │
      └───────┬────────┘      └───────┬────────┘               │
              │ UDP, lots signés HMAC (beacon-observation/1)   │
            ┌─▼──────────────────────▼─┐                       │
            │ beacons.netem (≙ Wi-Fi)  │ latence, gigue, débit, │
            │ 1 processus par équipe   │ pertes, coupures       │
            └────────────┬─────────────┘                       │
                         │                                     │
         ┌───────────────▼─────────────────────────────────────▼───┐
         │ Code de match (autonomy.controller)                     │
         │  ObservationReceiver ─► BeaconFusion ─► StateEstimator  │
         └─────────────────────────────────────────────────────────┘
```

| Élément | Fichier | Rôle |
|---|---|---|
| Ports de balise | `arena.gd` (`start_beacon_streams`), `camera_stream.gd` (`beacon_targets`, `withheld_camera_ids`) | Chaque image d'une caméra de balise est recopiée sur le port de sa balise, sans rendu supplémentaire. Avec `withhold_from_robot`, ces caméras disparaissent du flux du robot. |
| Contrat | `beacons/contract.py` | Schéma `beacon-observation/1`, encodage, authentification par équipe. |
| Perception | `beacons/perception.py` | Image → observations. Réutilise la détection ArUco et la calibration existantes (`autonomy.vision`). |
| Processus balise | `beacons/node.py` | Réception caméra, acquisition, traitement, publication, pannes, occultations, enregistrement brut local. |
| Réseau | `beacons/netem.py` | Émulation du lien balises → robot. |
| Réception robot | `beacons/receiver.py` | Réception UDP authentifiée, déduplication, statistiques. |
| Fusion | `beacons/fusion.py` | Correction de pose datée, contrôle d'âge, réacquisition, modèle du monde (adversaires, pierres). |
| Banc | `beacons/deploy.py`, `beacons/matrix.py`, `beacons/analysis.py` | Lancement des processus autour d'un match, matrice de validation, analyse hors ligne (vérité terrain réservée à l'évaluation). |

Le traitement était auparavant fait dans le contrôleur de match (`AutonomousController._camera`, branche
`beacon_cameras`). Il en a été extrait vers `beacons/perception.py`. Cette branche reste disponible, en
appelant le même pipeline et la même fusion, pour comparer les deux architectures (mode `inline`).

## 2. Contrat d'observation `beacon-observation/1`

Une balise publie des **lots** (`ObservationBatch`), un datagramme UDP chacun.

### 2.1 Lot

| Champ | Type | Sens |
|---|---|---|
| `schema` | `"beacon-observation/1"` | Toute autre valeur est refusée. |
| `team` | `"yellow"` \| `"blue"` | Équipe propriétaire. Un robot refuse les lots d'une autre équipe. |
| `beacon_id` | chaîne | Identité stable du calculateur, p. ex. `yellow-central`. |
| `camera_id` | chaîne | Caméra analysée (`central`, `lateral`, `support_a`…). |
| `sequence` | entier ≥ 0 | +1 par lot. Les trous signalent des lots perdus ; un lot plus ancien que le dernier reçu est ignoré. |
| `publish_time_s` | réel \| null | Estimation par la balise de l'horloge de match à l'envoi. |
| `status` | objet | Santé de la balise (§ 2.3). |
| `analysed` | objet | `frames`, `first_time_s`, `last_time_s`, `kinds` : images analysées depuis le lot précédent. Un lot sans observation mais avec `frames > 0` signifie « regardé, rien vu ». |
| `observations` | liste | Objets `Observation` (§ 2.2). |
| `diag` | objet | Diagnostic de simulation uniquement (`send_mono_us`) ; jamais nécessaire au consommateur. |

Une balise publie aussi des lots vides : ce sont ses battements de cœur. Si aucun lot n'arrive, la balise est
muette (panne ou réseau coupé) ; ce cas est distinct de « rien vu ».

### 2.2 Observation

| Champ | Type | Sens |
|---|---|---|
| `kind` | `robot`, `opponent_robot`, `stone`, `construction`, `pami`, `unknown` | `robot` = notre robot. `construction` et `pami` sont réservés (§ 6). |
| `acquisition_time_s` | réel | Instant d'exposition de l'image, **en horloge de match** (§ 3). |
| `frame` | `"world"` | Repère monde : origine au centre de la table, +X vers le fond (opposé au public), +Y vers le côté jaune, +Z vers le haut, mètres. |
| `position_m` | `[x, y, z]` | Position dans le repère monde. |
| `yaw_rad` | réel \| null | Cap autour de +Z. `null` si inconnu. |
| `yaw_period_rad` | 2π ou π | π pour un objet symétrique (pierre). |
| `covariance` | 3×3 | Covariance de (x, y, cap), axes du monde. Lignes et colonnes du cap à 0 si le cap est inconnu. |
| `identity` | objet | `marker_id`, `team`, `label` ; pour une pierre : `level`, `face`. |
| `valid` | booléen | `false` : détecté mais inutilisable. La position n'a alors aucun sens. |
| `validity` | chaîne | `ok`, `too_small`, `reprojection`, `no_upward_solution`, `plane_size`, `ambiguous`… |
| `quality` | objet | Propre au détecteur : `side_px`, `reprojection_px`, `image_xy`, `processing_ms`… |
| `source` | objet | `camera_id`, `calibration_id`, `frame_sequence`. |
| `obs_id` | chaîne | `<équipe>-<caméra>:<séquence image>:<index>`. |

Le consommateur ne doit **jamais** utiliser une observation invalide pour estimer une pose. Il peut s'en
servir comme indice de présence.

### 2.3 État de la balise (`status`)

`state` (`starting`, `ok`, `degraded`, `no_camera`, `stopping`), `frames_received`, `frames_processed`,
`frames_skipped` (images écrasées pendant que le calculateur était occupé ou décimées), `last_frame_time_s`,
`processing_ms_last`, `processing_ms_mean`, `clock` (origine de l'horodatage, `match_clock` en simulation),
`detail`.

### 2.4 Transport et authentification

Un paquet a la forme `BOB1` (4 octets) + HMAC‑SHA256(clé d'équipe, corps) (32 octets) + corps JSON UTF‑8.
Sa taille est limitée à 60 000 octets.

- La clé est **propre à chaque équipe** et fournie hors bande. Dans le banc, le lanceur la génère pour chaque
  match et la transmet par la variable `BEACON_TEAM_KEY`. Sur la table réelle, elle serait provisionnée sur le
  Pi et sur le robot.
- Un paquet signé avec la clé d'une autre équipe, annonçant une autre équipe, altéré, ou d'un autre schéma est
  rejeté et compté (`receiver.stats`).
- Le HMAC authentifie l'émetteur mais **ne chiffre pas** le contenu. L'adversaire qui écoute le réseau peut lire
  les positions publiées. Si c'est un problème, il faudra chiffrer (AEAD) ; ce n'est pas implémenté.

Ordre de grandeur mesuré : environ 1,3 ko par lot avec deux observations, soit environ 250 kbit/s pour deux
balises publiant à 10 Hz. Le JSON est volontairement lisible ; un encodage binaire tiendrait en environ 60
octets par observation (piste en § 8).

## 3. Horloge

`acquisition_time_s` est dans **l'horloge des capteurs du robot**, l'horloge de match. La fusion applique
chaque correction à l'instant d'acquisition : `StateEstimator.apply_absolute` calcule l'innovation par rapport
à la pose estimée à cet instant, puis la reporte sur la pose courante. Une erreur d'horloge se traduit donc
directement par une erreur de position, de l'ordre de la vitesse × le décalage : 0,35 m/s × 10 ms = 3,5 mm.

- **Simulation** : l'heure vient des métadonnées de l'image produite par Godot (`status.clock = "match_clock"`).
- **Raspberry Pi** : la balise doit être synchronisée avec le robot, par exemple chrony/NTP sur le réseau de
  l'équipe avec le robot comme serveur, ou PTP. Elle doit aussi horodater l'image à l'exposition (horodatage
  capteur de libcamera), pas à la fin du traitement. Elle renseigne alors `status.clock` (p. ex.
  `"chrony:<offset estimé>"`). La précision visée est de l'ordre de la milliseconde ; elle reste à vérifier sur
  le matériel.

## 4. Côté robot : ce que le code de match utilise

```python
from beacons.receiver import ObservationReceiver
from beacons.fusion import BeaconFusion, FusionConfig

receiver = ObservationReceiver(team, key, bind=("0.0.0.0", 8821)).start()  # même classe sur le robot réel
controller = AutonomousController(..., observation_source=receiver)        # lit receiver.drain() à chaque tick
```

`BeaconFusion` (configurable par `controller.beacon_fusion` ou `distributed_perception.fusion`) :

| Paramètre | Défaut | Effet |
|---|---|---|
| `max_age_s` | 0,5 | Une observation plus vieille à son arrivée est ignorée (`stale`). |
| `sigma_scale` | 1,0 | Facteur de prudence sur l'incertitude annoncée par la balise. |
| `relocalize`, `relocalize_min`, `relocalize_window_s`, `relocalize_spread_m`, `relocalize_spread_rad` | oui, 4, 1 s, 3 cm, 0,06 rad | Réacquisition. Si la dérive dépasse le 3σ de l'estimateur (glissement translationnel invisible aux codeurs et au gyroscope), l'estimateur rejetterait toutes les corrections. Quand au moins 4 corrections rejetées en 1 s concordent entre elles, leur innovation moyenne est appliquée. |
| `opponent_memory_s` | 1,0 | Durée de validité d'un adversaire vu par une balise (`fusion.opponents(t)`). |

`fusion.heard` indique, par balise, le dernier lot reçu et son état. Une balise muette se voit ainsi, au lieu
d'être crue sans limite de temps.

Le code de match **n'a besoin d'aucune image fixe ni de leur calibration**. Il ne lit ni le simulateur ni la
vérité terrain pour ces observations. La seule différence entre simulation et matériel est l'adresse UDP.

## 5. Côté balise : ce qu'un Raspberry Pi doit faire

Entrées :

1. Les images de sa caméra (libcamera / Picamera2), horodatées à l'exposition dans l'horloge de match (§ 3).
2. Un fichier de calibration au format `sensor_foundations.contracts.CameraCalibration` : intrinsèques,
   distorsion, `parent_frame = "world"` et `parent_from_optical` (4×4, repère optique → monde). Il est mesuré
   sur la table après la pose du mât. Le simulateur écrit le sien dans `runs/<run>/beacons/<cam>_calibration.json`.
3. La clé d'équipe, l'adresse et le port UDP du robot, l'équipe, l'identifiant de balise.
4. Les identifiants ArUco des plaques (`own_marker`, `opponent_marker`), attribués par l'organisateur. Ceux du
   simulateur, 6 pour jaune et 1 pour bleu, sont provisoires.

Traitement (repris de `beacons/perception.py`, OpenCV ≥ 4.7, NumPy) :

1. Décodage en niveaux de gris, puis détection ArUco `DICT_4X4_50` avec raffinement sous-pixel des coins.
2. Pour chaque plaque de robot (70 mm, horizontale, à 0,4503 m) :
   - PnP IPPE carré, qui doit trouver une solution dont la normale pointe vers le haut (filtre des fausses
     détections) ;
   - la **position et le cap** viennent de l'intersection des quatre coins, une fois corrigés de la distorsion,
     avec le plan horizontal z = 0,4503 m (`PlaneTagLocalizer`). La taille projetée doit valoir 70 mm à ±15 %.
3. Pour les pierres (option `detect_stones`) : `stone_hypotheses` dans le repère monde.
4. Une observation est produite par détection, valide ou non, avec sa raison.

Sortie : un lot toutes les `1/publish_hz` secondes, même vide, ou un lot par image traitée (`publish_hz: null`).

Comportements attendus : ne garder que la dernière image si le traitement prend du retard (jamais de file
d'attente qui vieillit) ; continuer à émettre des lots vides quand rien n'est vu ; ne jamais émettre
d'observation `valid` sans calibration chargée.

**Pourquoi la méthode du plan ?** Vu depuis un mât, en incidence rasante, la profondeur PnP d'un tag de 70 mm
de 20 à 30 px est sa composante la moins précise. Sur 200 images rendues de la balise centrale, avec la vérité
terrain :

| Méthode | Erreur p50 | Erreur p95 | Erreur max | Erreur dans 2σ annoncé |
|---|---|---|---|---|
| PnP (ancienne méthode du contrôleur) | 20,2 mm | 59,6 mm | 105,9 mm | 38 % |
| Plan z connu | 2,0 mm | 3,5 mm | 4,6 mm | 100 % |

Ce résultat repose sur une calibration **parfaite** (simulateur). Sur la table, l'erreur sera dominée par la
calibration extrinsèque et par la hauteur réelle de la plaque, qui varie si le robot s'incline. Le modèle
d'incertitude du plan (0,5 px, ±3 mm de hauteur, plancher de 4 mm) est une hypothèse à remesurer.

## 6. Extensions prévues

| Type | État | Notes |
|---|---|---|
| `robot` (notre robot) | implémenté, utilisé pour la pose | Méthode du plan. |
| `opponent_robot` | implémenté, gardé dans `fusion.world` / `fusion.opponents()` | La hauteur de la plaque adverse est supposée identique (0,4503 m) : à vérifier, sinon utiliser la méthode PnP pour l'adversaire. Pas encore utilisé par la stratégie (le lidar sert à l'évitement). |
| `stone` | implémenté (`detect_stones: true`), non activé dans les matchs | Réutilise `stone_hypotheses`. À 1920×1080, depuis le mât, les marqueurs de face sont vus en incidence oblique : précision non mesurée. |
| `construction` | type réservé | Agrégat de pierres empilées (niveau, zone) : à construire au-dessus des observations `stone`. |
| `pami` | type réservé | Les PAMI devront porter un marqueur identifiable ; aucun détecteur n'est écrit. |

Ajouter un type = ajouter un détecteur dans `BeaconPipeline` qui produit des `Observation` du nouveau `kind`.
Le contrat, le transport et le récepteur ne changent pas. Seuls les consommateurs décident de leur usage.

## 7. Simulation et paramètres

Section `distributed_perception` d'une configuration de run (`autonomy/configs/dp_*.json`) :

```json
"distributed_perception": {
  "mode": "distributed",
  "robot_method": "plane",
  "cameras": {"central": {"hz": 10, "resolution_px": [1920, 1080]}, "lateral": {"hz": 10, "resolution_px": [1920, 1080]}},
  "node": {"publish_hz": 10, "processing": {"time_scale": 1.0, "extra_ms": 0.0},
           "outages": [{"start_s": 20, "end_s": 50}], "record_raw": {"enabled": false, "every_n": 1}},
  "nodes": {"central": {"occlusions": [{"start_s": 15, "end_s": 60, "region": [0, 0, 1, 1]}]}},
  "network": {"latency_ms": 4, "jitter_ms": 2, "loss": 0.005, "bandwidth_kbps": 2000, "background_kbps": 0,
              "queue_limit_bytes": 65536, "burst": {"p_enter": 0.02, "p_exit": 0.25}, "outages": [], "seed": 1},
  "fusion": {"max_age_s": 0.5}
}
```

`mode` vaut `distributed` (balises séparées), `inline` (ancienne architecture : images brutes vers le
contrôleur) ou `off` (capteurs embarqués seuls).

Chaque grandeur est simulée indépendamment :

| Grandeur | Où | Paramètre |
|---|---|---|
| Fréquence d'acquisition | caméra Godot ; décimation sur la balise | `cameras.<id>.hz`, `node.acquisition_hz` |
| Temps de traitement | mesuré sur la machine hôte, puis mis à l'échelle | `node.processing.time_scale`, `extra_ms` |
| Fréquence de publication | balise | `node.publish_hz` (`null` = dès qu'un résultat est prêt) |
| Latence réseau, gigue | `netem` | `latency_ms`, `jitter_ms` |
| Débit, congestion | `netem` | `bandwidth_kbps`, `background_kbps`, `queue_limit_bytes` |
| Pertes de paquets | `netem` | `loss`, `burst` (Gilbert‑Elliott) |
| Coupure de connexion | `netem` | `outages` (horloge de match) |
| Panne d'une balise | balise | `node.outages` |
| Occultation | balise (masque sur l'image réelle) | `node.occlusions` |

Les balises analysent **les images rendues par Godot**, jamais la vérité terrain. La seule entrée du processus
est le flux JPEG de sa caméra et son fichier de calibration.

**Vidéo brute pour le diagnostic.** Avec `record_raw.enabled`, chaque balise enregistre ses JPEG et un index
dans `runs/<run>/beacons/<cam>_raw/`. Ces images servent à rejouer `BeaconPipeline` hors ligne. Le code de match
n'en a jamais besoin. En dehors du match, les modes `--stream` et `--sensor-foundations` sans section `beacons`
fournissent toujours toutes les caméras au poste de développement (README, `watch_aruco.py`).

**Ports.** Par défaut, `base_port = port du flux + 100`. Jaune utilise `base_port + i`, bleu
`base_port + 10 + i`, où `i` est l'indice de la caméra dans `cameras`. Chaque port n'accepte que le jeton
contrôleur de son équipe quand `--controller-auth` est actif.

Commandes :

```sh
# un match distribué (Godot lancé par le runner)
python -m autonomy.run --config autonomy/configs/dp_distributed.json --out runs/dp1 --launch-godot
python -m beacons.analysis runs/dp1                       # métriques (vérité terrain réservée à l'évaluation)
# matrice complète (≈ 1 h, temps réel)
python -m beacons.matrix --out runs/dp_matrix --seeds 0 1
# tests
python -m unittest tests.python.test_beacons
RUN_CAMERA_GRAPHICAL=1 python -m unittest tests.python.test_beacon_ports_integration
```

## 8. Limites et travail restant

- **Pas de mesure sur Raspberry Pi.** Il faut mesurer sur le Pi retenu, avec la caméra retenue, à la
  résolution retenue : temps de décodage (ou capture directe en niveaux de gris), de détection et d'estimation,
  température, et cadence soutenue sur 100 s. Ensuite seulement, fixer `acquisition_hz` et `publish_hz`.
- **Réseau émulé, pas mesuré.** Les profils « nominal » et « surchargé » sont des hypothèses. Il faut mesurer le
  Wi-Fi ou le lien filaire réel sur le lieu (RTT, pertes, débit) et rejouer ces mesures dans `netem`.
- L'émulateur travaille en temps réel. La simulation tourne à un facteur temps réel proche de 1 (mesuré dans
  chaque run). Si elle ralentissait, les latences réseau seraient surévaluées en temps de match.
- Calibration parfaite en simulation. La précision du plan (2 à 4 mm) est une borne basse.
- La synchronisation d'horloge est idéale en simulation (§ 3).
- La publication périodique non synchronisée avec les images ajoute de 0 à 1/`publish_hz` de latence, selon la
  phase. La publication immédiate supprime ce terme (voir le rapport).
- Le JSON est verbeux : il dépasse vite un lien de quelques dizaines de kbit/s. Un encodage compact ou une
  priorité aux observations du robot (les adversaires et les pierres ensuite) serait nécessaire sur un réseau
  saturé.
- Le HMAC authentifie sans chiffrer ; la clé est générée à chaque match par le banc.
- Seuls `central` et `lateral` ont été évalués. Les sites `support_a` et `support_b` sont pris en charge (ce
  sont aussi des identifiants de caméra) mais n'ont pas été mesurés.
- Le superviseur à deux programmes (`match_supervisor.py`) ne lance pas encore les balises. Le runner
  `autonomy.run` le fait pour une équipe. Le support dans le superviseur reste à faire, avec les mêmes classes.

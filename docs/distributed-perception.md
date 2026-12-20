# Perception distribuée des balises (DISTRIBUTED-PERCEPTION-001)

Pendant un match, les caméras fixes n'envoient plus leurs images au robot. Chaque balise dispose de son
propre calculateur (prévu : un Raspberry Pi). Ce calculateur analyse les images de sa caméra et transmet au
robot de son équipe des **observations horodatées** : identité, type, position, orientation, incertitude et
validité. Le code de match ne reçoit plus que ces observations. Il les fusionne avec ses capteurs embarqués
(codeurs, gyroscope, lidar, caméra embarquée).

Ce document décrit les interfaces à respecter pour porter les balises sur Raspberry Pi sans réécrire le code
de match. Les mesures sont dans le [rapport de validation](validation/DISTRIBUTED-PERCEPTION-001.md).

> **Aucune performance n'est validée sur Raspberry Pi.** Les temps de traitement indiqués ont été mesurés sur
> le Mac de développement. Le scénario « calculateur lent » applique un facteur ×6 supposé, pas une mesure ;
> l'étude de résolution (§ 9) aussi est mesurée sur le Mac. Un banc matériel reste à faire (§ 8).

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
              │ UDP, lots signés (beacon-observation/2)  ▲     │
            ┌─▼──────────────────────▼─┐   rapports BRP2 │     │
            │ beacons.netem (≙ Wi-Fi)  │ (lien retour,   │     │
            │ 1 processus par équipe   │  débit adaptatif)     │
            └──────┬──────────────┬────┘                 │     │
                   │              │                      │     │
   ┌───────────────▼───────────┐ ┌▼──────────────────────┴─────▼──────────┐
   │ Station PAMI              │ │ Code de match (autonomy.program)       │
   │ team_station.beacons      │ │  ObservationReceiver ─► BeaconFusion   │
   │ obstacles + couverture    │ │  ─► StateEstimator                     │
   └───────────────────────────┘ └────────────────────────────────────────┘
```

Chaque équipe a sa propre chaîne (balises, réseau émulé, clé) ; `match_supervisor.py` lance celles des deux
équipes (§ 7.1). Aucune image n'atteint le robot ni la station pour les caméras de balise.

| Élément | Fichier | Rôle |
|---|---|---|
| Ports de balise | `arena.gd` (`start_beacon_streams`), `camera_stream.gd` (`beacon_targets`, `withheld_camera_ids`) | Chaque image d'une caméra de balise est recopiée sur le port de sa balise, sans rendu supplémentaire. Avec `withhold_from_robot`, ces caméras disparaissent du flux du robot. |
| Contrat | `beacons/contract.py`, `beacons/compact.py` | Schéma `beacon-observation/2`, encodages JSON et compact, authentification par équipe. |
| Perception | `beacons/perception.py` | Image → observations. Réutilise la détection ArUco et la calibration existantes (`autonomy.vision`). |
| Processus balise | `beacons/node.py` | Réception caméra, acquisition, traitement, priorités, publication (périodique, immédiate ou adaptative), redémarrages, pannes, occultations, enregistrement brut local. |
| Réseau | `beacons/netem.py` | Émulation du lien balises → robot. |
| Réception | `beacons/receiver.py` | Réception UDP authentifiée, ordre par démarrage de balise, rapports pour le débit adaptatif, statistiques. Même classe au robot et à la station. |
| Station PAMI | `team_station/beacons.py` | Source d'observations de la station : obstacles et couverture issus des balises, sans vidéo. |
| Superviseur | `beacons/supervised.py`, `match_supervisor.py` | Lancement des balises des deux équipes autour d'un match à deux programmes, isolation des données. |
| Fusion | `beacons/fusion.py` | Correction de pose datée, contrôle d'âge, réacquisition, modèle du monde (adversaires, pierres). |
| Banc | `beacons/deploy.py`, `beacons/matrix.py`, `beacons/analysis.py`, `beacons/resolution_study.py`, `examples/distributed_perception/full_match.py` | Lancement des processus, matrice de validation, analyse hors ligne (vérité terrain réservée à l'évaluation), étude de résolution, matchs complets à deux équipes. |

Le traitement était auparavant fait dans le contrôleur de match (`AutonomousController._camera`, branche
`beacon_cameras`). Il en a été extrait vers `beacons/perception.py`. Cette branche reste disponible, en
appelant le même pipeline et la même fusion, pour comparer les deux architectures (mode `inline`).

## 2. Contrat d'observation `beacon-observation/2`

Une balise publie des **lots** (`ObservationBatch`), un datagramme UDP chacun. Le schéma 2 remplace le
schéma 1 : identités absolues, gestion des redémarrages, carte de couverture, encodage compact. Un
consommateur refuse tout autre schéma.

### 2.1 Lot

| Champ | Type | Sens |
|---|---|---|
| `schema` | `"beacon-observation/2"` | Toute autre valeur est refusée. |
| `team` | `"yellow"` \| `"blue"` | Équipe propriétaire de la balise. Un consommateur refuse les lots d'une autre équipe. |
| `beacon_id` | chaîne | Identité stable du calculateur, p. ex. `yellow-central`. |
| `camera_id` | chaîne | Caméra analysée (`central`, `lateral`, `support_a`…). |
| `boot_id` | chaîne non vide | Tiré au hasard à chaque démarrage du processus de la balise (16 caractères hexadécimaux en simulation). |
| `boot_started_s` | réel \| null | Heure de match du démarrage, dès que la balise connaît l'horloge. |
| `sequence` | entier ≥ 0 | Repart de 0 à chaque démarrage, +1 par lot (§ 2.4). |
| `publish_time_s` | réel \| null | Estimation par la balise de l'horloge de match à l'envoi. |
| `status` | objet | Santé de la balise (§ 2.3). |
| `analysed` | objet | `frames`, `first_time_s`, `last_time_s`, `kinds` : images analysées depuis le lot précédent. Un lot sans observation mais avec `frames > 0` signifie « regardé, rien vu ». |
| `observations` | liste | Objets `Observation` (§ 2.2), triés par priorité (§ 2.6). |
| `coverage` | objet \| null | Carte de visibilité de la dernière image analysée (§ 2.5). `null` : pas de carte dans ce lot. |
| `dropped` | entier ≥ 0 | Observations écartées de ce lot faute de place (budget d'octets, § 2.6). |
| `diag` | objet | Diagnostic de simulation uniquement (`send_mono_us`) ; jamais nécessaire au consommateur. |

Une balise publie aussi des lots vides : ce sont ses battements de cœur. Si aucun lot n'arrive, la balise est
muette (panne, redémarrage ou réseau coupé) ; ce cas est distinct de « rien vu ».

### 2.2 Observation

| Champ | Type | Sens |
|---|---|---|
| `kind` | `robot`, `pami`, `stone`, `construction`, `unknown` | Type **physique** de l'objet, indépendant de l'équipe qui regarde. `construction` et `pami` sont réservés (§ 6). |
| `identity` | objet | Identité **absolue** (§ 2.2.1). |
| `acquisition_time_s` | réel | Instant d'exposition de l'image, **en horloge de match** (§ 3). |
| `frame` | `"world"` | Repère monde : origine au centre de la table, +X vers le fond, +Y vers le côté jaune, +Z vers le haut, mètres. |
| `position_m` | `[x, y, z]` \| `null` | Position dans le repère monde. **`null` si et seulement si `valid` est faux.** |
| `yaw_rad` | réel \| null | Cap autour de +Z. `null` si inconnu. |
| `yaw_period_rad` | 2π ou π | π pour un objet symétrique (pierre). |
| `covariance` | 3×3 | Covariance de (x, y, cap), axes du monde. Lignes et colonnes du cap à 0 si le cap est inconnu. |
| `valid` | booléen | `false` : détecté mais inutilisable (pas de position). |
| `validity` | chaîne | `ok`, `too_small`, `reprojection`, `no_upward_solution`, `ambiguous`, `not_applicable`, `rejected`. |
| `quality` | objet | Propre au détecteur : `side_px`, `reprojection_px`, `image_xy` (où regarder dans l'image, y compris pour une détection invalide), `processing_ms`… |
| `source` | objet | `camera_id`, `calibration_id`, `frame_sequence`. |
| `obs_id` | chaîne | `<équipe>-<caméra>:<séquence image>:<index>`. |

#### 2.2.1 Identité

```json
{"object_id": "blue/robot", "team": "blue", "marker": {"family": "aruco_4x4_50", "id": 1}}
```

- `object_id` : identifiant stable de l'objet sur la table (`yellow/robot`, `blue/robot`, plus tard
  `yellow/pami_1`…), `null` pour un objet anonyme (une pierre).
- `team` : équipe **propriétaire de l'objet**, `null` si l'objet n'appartient à personne.
- `marker` : marqueur qui l'a identifié. Pour une pierre, l'identité porte aussi `level` et `face`.

L'identité ne dépend pas de la balise qui l'observe : une balise bleue qui voit le robot jaune publie
`yellow/robot`, exactement comme une balise jaune. C'est le consommateur qui décide « c'est moi » ou « c'est
l'adversaire », en comparant `identity.team` à sa propre équipe. Le schéma 1 codait ce point de vue dans le
type (`robot` / `opponent_robot`), ce qui rendait les lots ambigus dès qu'ils sortaient de l'équipe. Les plaques
sont configurées par balise (`robot_markers`, `{marker_id: équipe}`), 6 jaune et 1 bleu dans le simulateur.

Le consommateur ne doit **jamais** utiliser une observation invalide pour estimer une pose. Il peut s'en
servir comme indice de présence (`quality.image_xy`).

### 2.3 État de la balise (`status`)

`state` (`starting`, `ok`, `degraded`, `no_camera`, `stopping`), `frames_received`, `frames_processed`
(depuis le démarrage courant), `frames_skipped` (images écrasées pendant que le calculateur était occupé, ou
décimées), `last_frame_time_s`, `processing_ms_last`, `processing_ms_mean`, `clock` (origine de l'horodatage,
`match_clock` en simulation), `detail`.

### 2.4 Redémarrage d'une balise

Un calculateur qui redémarre perd son compteur : sa séquence repart de 0. Avec le schéma 1, le robot ignorait
alors tous les lots jusqu'à ce que la séquence dépasse l'ancienne valeur, parfois pendant tout le reste du match.

Le récepteur (`ObservationReceiver.accept`) suit maintenant chaque balise **par démarrage** :

| Lot reçu | Décision | Compteur |
|---|---|---|
| Même `boot_id`, `sequence` > dernière | accepté (un saut compte les lots perdus) | `sequence_gaps` |
| Même `boot_id`, `sequence` ≤ dernière | doublon ou retard : ignoré | `stale_or_duplicate` |
| Nouveau `boot_id`, `boot_started_s` ≥ démarrage courant | **redémarrage** : accepté, la séquence repart de ce lot | `restarts` |
| `boot_id` déjà remplacé, ou démarré plus tôt | paquet tardif d'un processus mort : ignoré | `stale_boot` |

La fusion du robot journalise `beacon_restart` (ancien et nouveau `boot_id`). Une balise qui redémarre ne
transmet rien de son démarrage précédent : file, couverture et statistiques repartent de zéro.

### 2.5 Couverture : libre, occulté, inconnu

Ne rien voir n'est pas voir du vide. Chaque lot peut porter la carte de ce que la caméra **voyait** dans la
dernière image analysée, à hauteur de plaque (0,45 m) :

```json
"coverage": {"cell_m": 0.05, "x0": -1.0, "y0": -1.5, "nx": 40, "ny": 60, "height_m": 0.4503,
             "rle": [[0, 812], [1, 37], [2, 3], ...]}
```

Cellules ligne par ligne (y extérieur, x intérieur), codées en plages `[valeur, longueur]` :

| Valeur | Sens |
|---|---|
| 0 | hors champ, ou trop loin pour qu'une plaque y soit mesurable (moins de `min_side_px`) |
| 1 | **visible** : sans observation à cet endroit, la zone est vue libre |
| 2 | **occultée** : dans le champ, mais cachée maintenant, derrière un robot détecté (cylindre de 0,21 m de rayon et 0,5 m de haut) ou par une zone masquée de l'image |

La partie fixe (champ, résolution) se calcule une fois à partir de la calibration. La partie variable
(ombres des robots détectés, masques) est recalculée à chaque image (`beacons.perception.CoverageModel`, moins
de 0,5 ms en 1080p). Un consommateur combine les balises ainsi : visible si une balise voit le point, sinon
occulté si une balise l'a caché, sinon inconnu. Une carte n'est valable que tant que l'image qu'elle décrit
est récente : passé `coverage_max_age_s` (1 s à la station), la balise ne rend plus rien visible.

### 2.6 Transport, priorités et débit

Deux encodages portent le même contenu, au choix de la balise :

| Encodage | Préfixe | Corps | Lot de 2 robots, sans carte / avec carte |
|---|---|---|---|
| JSON | `BOB2` + HMAC‑SHA256 tronqué à 16 octets | JSON UTF‑8 | 1 706 / 2 171 octets |
| Compact | `BOC2` + HMAC‑SHA256 tronqué à 16 octets | binaire petit‑boutiste (`beacons/compact.py`) | 168 / 363 octets |

L'encodage compact code les positions au dixième de millimètre, le cap à 10⁻⁴ rad et les écarts‑types au
dixième de millimètre ; il omet `quality` (sauf `side_px`) et `source.calibration_id`. Un lot vide (battement
de cœur) fait 110 octets ; chaque observation ajoute 29 octets. La disposition exacte des champs est donnée en
tête de `beacons/compact.py`. Le récepteur accepte les deux préfixes, le HMAC couvre tout le corps.

Mécanismes pour un réseau saturé (`NodeConfig`) :

| Option | Effet |
|---|---|
| `publish_hz: null` | publication **immédiate** : un lot dès qu'une image est analysée, sans attendre la prochaine échéance. |
| `coalesce` (défaut vrai) | une seule observation par objet et par lot, la plus récente (les pierres : celles de la dernière image). |
| priorité | ordre fixe dans le lot : notre robot, le robot adverse, PAMI, constructions, pierres, inconnus ; les valides avant les invalides. |
| `max_batch_bytes` | au‑delà, la carte de couverture attend le lot suivant, puis les observations de plus basse priorité sont retirées ; leur nombre part dans `dropped`. |
| `coverage_every_s` | n'envoie la carte qu'à cette période. |
| `adaptive` | débit adaptatif (AIMD) : chaque consommateur qui rapporte (le robot) renvoie toutes les 0,5 s un rapport signé `BRP2` (lots reçus et perdus, écho de l'heure de publication). Perte > `max_loss`, aller‑retour > `max_rtt_ms` ou rapport absent pendant `report_timeout_s` : la fréquence est divisée par 2 ; sinon +`step_hz`, entre `min_hz` et `max_hz`. |

Authentification : la clé est **propre à chaque équipe** et fournie hors bande. Un paquet signé avec la clé
d'une autre équipe, annonçant une autre équipe, altéré, ou d'un autre schéma est rejeté et compté. Le HMAC
authentifie l'émetteur mais **ne chiffre pas** : l'adversaire qui écoute peut lire les positions publiées.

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

receiver = ObservationReceiver(team, key, bind=("0.0.0.0", 8821),       # même classe sur le robot réel
                                report_to=("192.168.1.20", 8830)).start() # rapports vers les balises (optionnel)
controller = AutonomousController(..., observation_source=receiver)        # lit receiver.drain() à chaque tick
```

Sous le superviseur, `autonomy.program` le fait seul : il lit `MATRIX_BEACON_PORT`, `MATRIX_BEACON_KEY`
(hexadécimal) et `MATRIX_BEACON_REPORTS` (`hôte:port`), et prend la configuration de fusion dans
`distributed_perception.fusion` de son fichier `--config`. Sans ces variables, il fonctionne comme avant, sans
balises.

La fusion tranche l'identité ainsi : une observation `kind = "robot"` dont `identity.team` est l'équipe du
robot est une correction de pose ; celle d'une autre équipe est un adversaire (`fusion.opponents(t)`), indexé
par `identity.object_id`.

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

### 4.1 Côté station PAMI

La station (`team_station.main`) choisit les chemins des PAMI à partir d'un modèle du monde
(`team_station.observations.WorldModel`) alimenté par des sources d'observations. Avec `--perception beacons`
(ou `auto`, le défaut, quand le superviseur fournit les balises), la source est `team_station.beacons.BeaconSource` :

- elle ouvre son propre `ObservationReceiver` sur `MATRIX_STATION_BEACON_PORT` avec la clé
  `MATRIX_STATION_BEACON_KEY` ; le réseau émulé lui délivre les mêmes lots qu'au robot (une émission radio
  entendue par deux récepteurs) ;
- chaque observation valide devient un obstacle : `own_robot`, `opponent_robot` (d'après `identity.team`),
  `stone`… ; les observations invalides sont ignorées ;
- chaque carte de couverture met à jour ce que la balise voit, tant que l'image décrite a moins de 1 s.

Le statut d'un chemin suit la priorité **bloqué > occulté > inconnu > libre** : bloqué si un obstacle coupe le
chemin, occulté si une partie est cachée en ce moment, inconnu si une partie n'est couverte par aucune balise,
libre seulement s'il est entièrement visible et dégagé. Avec `--unknown-policy avoid`, les chemins occultés ou
inconnus ne sont pas utilisés ; avec `allow` (défaut), ils passent après un chemin libre qui marque autant de
douves. Le journal de décision donne, par chemin, `status`, `unknown` (part non visible) et `occluded`.

La station n'importe ni OpenCV ni le flux caméra dans ce mode (vérifié par un test). Le mode `cameras`
(analyse locale des JPEG des caméras fixes) reste disponible, mais il n'est plus nécessaire.

## 5. Côté balise : ce qu'un Raspberry Pi doit faire

Entrées :

1. Les images de sa caméra (libcamera / Picamera2), horodatées à l'exposition dans l'horloge de match (§ 3).
2. Un fichier de calibration au format `sensor_foundations.contracts.CameraCalibration` : intrinsèques,
   distorsion, `parent_frame = "world"` et `parent_from_optical` (4×4, repère optique → monde). Il est mesuré
   sur la table après la pose du mât. Le simulateur écrit le sien dans `runs/<run>/beacons/<cam>_calibration.json`.
3. La clé d'équipe, la ou les adresses UDP des consommateurs (robot, station), l'équipe, l'identifiant de balise,
   et l'adresse où écouter les rapports des consommateurs si le débit adaptatif est utilisé.
4. La table des plaques `robot_markers` (`{marker_id: équipe}`), attribuée par l'organisateur. Celle du
   simulateur, `{6: "yellow", 1: "blue"}`, est provisoire.

Traitement (repris de `beacons/perception.py`, OpenCV ≥ 4.7, NumPy) :

1. Décodage en niveaux de gris, puis détection ArUco `DICT_4X4_50` avec raffinement sous-pixel des coins.
2. Pour chaque plaque de robot (70 mm, horizontale, à 0,4503 m) :
   - PnP IPPE carré, qui doit trouver une solution dont la normale pointe vers le haut (filtre des fausses
     détections) ;
   - la **position et le cap** viennent de l'intersection des quatre coins, une fois corrigés de la distorsion,
     avec le plan horizontal z = 0,4503 m (`PlaneTagLocalizer`). La taille projetée doit valoir 70 mm à ±15 %.
3. Pour les pierres (option `detect_stones`) : `stone_hypotheses` dans le repère monde.
4. Une observation est produite par détection, valide ou non, avec sa raison ; une observation invalide n'a
   pas de position.
5. La carte de couverture de l'image (`CoverageModel`) : champ fixe calculé une fois, ombres des robots
   détectés et zones masquées recalculées à chaque image.

Sortie : un lot toutes les `1/publish_hz` secondes, même vide, ou un lot par image traitée (`publish_hz: null`),
ou à la fréquence décidée par le débit adaptatif. Au démarrage, la balise tire un nouveau `boot_id` et
reprend sa séquence à 0 : elle ne doit rien conserver d'un démarrage précédent.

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
| `robot` de notre équipe | implémenté, utilisé pour la pose | Méthode du plan. |
| `robot` de l'autre équipe | implémenté : `fusion.opponents()` au robot, obstacle `opponent_robot` à la station | La hauteur de la plaque adverse est supposée identique (0,4503 m) : à vérifier, sinon utiliser la méthode PnP pour l'adversaire. Pas encore utilisé par la stratégie du robot (le lidar sert à l'évitement). |
| `stone` | implémenté (`detect_stones: true`), non activé dans les matchs | Réutilise `stone_hypotheses`. À 1920×1080, depuis le mât, les marqueurs de face sont vus en incidence oblique : précision non mesurée. |
| `construction` | type réservé | Agrégat de pierres empilées (niveau, zone) : à construire au-dessus des observations `stone`. |
| `pami` | type réservé | Les PAMI devront porter un marqueur identifiable ; aucun détecteur n'est écrit. |

Ajouter un type = ajouter un détecteur dans `BeaconPipeline` qui produit des `Observation` du nouveau `kind`
avec une identité absolue (`object_id`, `team`). Le contrat, le transport et le récepteur ne changent pas ;
l'encodage compact attribue un code à chaque `kind` de `KINDS`. Seuls les consommateurs décident de leur usage.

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
| Redémarrage d'une balise | balise : nouveau `boot_id`, séquence à 0, muette pendant `down_s` | `node.reboots` (`[{"at_s", "down_s"}]`) |
| Occultation | balise (masque sur l'image réelle, signalé occulté dans la couverture) | `node.occlusions` |
| Encodage, priorités, budget | balise | `node.compact`, `coalesce`, `max_batch_bytes`, `coverage_every_s` (§ 2.6) |
| Débit adaptatif | balise ← rapports du robot (lien retour émulé `network_reverse`) | `node.adaptive` |
| Résolution, ROI, sous‑échantillonnage | balise | `cameras.<id>.resolution_px`, `node.detection` (§ 9) |

Les balises analysent **les images rendues par Godot**, jamais la vérité terrain. La seule entrée du processus
est le flux JPEG de sa caméra et son fichier de calibration.

**Vidéo brute pour le diagnostic.** Avec `record_raw.enabled`, chaque balise enregistre ses JPEG et un index
dans `runs/<run>/beacons/<cam>_raw/`. Ces images servent à rejouer `BeaconPipeline` hors ligne. Le code de match
n'en a jamais besoin. En dehors du match, les modes `--stream` et `--sensor-foundations` sans section `beacons`
fournissent toujours toutes les caméras au poste de développement (README, `watch_aruco.py`).

### 7.1 Match à deux équipes sous le superviseur

`match_supervisor.py` lance les balises **des deux équipes** quand sa configuration contient une section
`beacons` (même contenu que `distributed_perception`, plus `teams`, `teams_override`, `station`, `out_dir` ;
détail dans `beacons/supervised.py`). Il :

1. écrit une configuration capteurs dérivée (caméras de balise activées et retirées du flux des robots,
   répertoire où le simulateur dépose les calibrations des balises) ;
2. après le démarrage du simulateur, lance par équipe les balises, le réseau émulé aller et retour, avec une
   **clé tirée au hasard par équipe** ;
3. ne transmet à chaque programme que les variables de son équipe : `MATRIX_BEACON_PORT`,
   `MATRIX_BEACON_KEY`, `MATRIX_BEACON_REPORTS` au robot, `MATRIX_STATION_BEACON_PORT`,
   `MATRIX_STATION_BEACON_KEY` à la station de l'équipe qui a des PAMI ;
4. écrit en fin de match `out_dir/<équipe>/summary.json` et une ligne `{"event": "beacons_summary"}`.

Isolation : clés, ports et processus distincts par équipe ; un lot d'une équipe est refusé par les
récepteurs de l'autre (clé ou nom d'équipe), y compris si la clé fuyait. Comme pour les jetons, c'est une
protection contre les erreurs dans un banc local de confiance, pas un bac à sable du système. Le simulateur doit
tourner **fenêtré** (`"headless": false`) : en mode headless, Godot ne rend aucune image, et le superviseur
refuse cette combinaison.

```sh
python -m examples.distributed_perception.full_match --out runs/dp-full     # 4 matchs complets, ≈ 10 min
```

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
python -m unittest tests.python.test_beacons tests.python.test_beacons_v2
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
- Sur un lien de quelques dizaines de kbit/s, le JSON n'est plus utilisable (aucune correction de pose
  acceptée à 16 kbit/s) ; l'encodage compact avec coalescence, priorités et débit adaptatif l'est (rapport,
  § 6). Les seuils du débit adaptatif (`max_loss`, `max_rtt_ms`) sont des réglages de simulation à reprendre
  sur le réseau réel.
- Le HMAC authentifie sans chiffrer ; la clé est générée à chaque match par le banc.
- Seuls `central` et `lateral` ont été évalués. Les sites `support_a` et `support_b` sont pris en charge (ce
  sont aussi des identifiants de caméra) mais n'ont pas été mesurés.
- Les balises en simulation exigent un Godot fenêtré (le mode headless ne rend pas les caméras).
- L'occultation de la carte de couverture ne vient que des robots détectés et des zones masquées de l'image :
  un objet non détecté n'occulte rien.
- La station traite notre propre robot comme un obstacle fixe à l'instant de la décision ; dans les matchs à
  deux équipes, il bloque souvent les couloirs des PAMI entre 80 et 85 s (rapport, § 6.3).

## 9. Résolution, sous‑échantillonnage et régions d'intérêt

Options de détection d'une balise (`node.detection`, `BeaconPipeline(detection=...)`) :

| Option | Effet |
|---|---|
| `scale` (< 1) | détection sur une copie réduite (`INTER_AREA`), puis **confirmation** de chaque marqueur par une détection dans une fenêtre de l'image complète (coins de pleine résolution) ; non retrouvé → observation invalide `rejected` |
| `min_side_px` | 16 par défaut : quand l'image cherchée est réduite, un marqueur plus petit **dans l'image réduite** devient une observation invalide `too_small` (`quality.detect_side_px`) |
| `decode_reduced` (2, 4, 8) | le décodeur JPEG produit directement l'image réduite ; utile seulement en simulation (un Pi reçoit du YUV) |
| `roi` | `{"enabled", "margin_px", "full_scan_every"}` : entre deux balayages complets, détection seulement autour des marqueurs de l'image précédente |

Synthèse de l'étude (`python -m beacons.resolution_study`, rapport § 6.4, mesures sur le Mac) : la résolution
sert d'abord la portée (plaque la plus lointaine : 14,5 px en 1080p, sous le seuil de 18 px ; 46 px en 16 MP).
En 16 MP, la détection pleine image coûte ≈ 190 ms ; le sous‑échantillonnage ×0,5 confirmé garde toutes les
plaques à la précision de la pleine résolution (≤ 0,6 mm) pour ≈ 33 ms, et le suivi par ROI descend à ≈ 9 ms
entre deux balayages complets. Sans garde-fou, les petites plaques de l'image réduite donnaient des positions
fausses de plusieurs centimètres ; le seuil et la confirmation les transforment en observations invalides
(erreur maximale 2,6 mm sur toute l'étude). Les temps sur Raspberry Pi restent à mesurer.

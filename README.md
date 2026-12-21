# Prototype Godot Eurobot 2027

Ouvrir `project.godot` dans Godot 4 et appuyer sur **F6 depuis main.tscn** ou **F5**. Depuis ce dossier, le jeu se lance aussi avec `godot --path .` après import des ressources.

- **1 à 5** sélectionnent la vue générale, la caméra centrale, la caméra latérale, la caméra embarquée et la seconde caméra centrale (équipe bleue, `--camera=central_blue`). Elle est montée sur son propre mât, symétrique de la caméra centrale par rapport à l'axe x = 0 (x = −0,11 m). Sa pose peut être redéfinie avec `camera_mounts_godot_m.central_blue`. En mode capteurs (`--sensor-foundations`), elle est désactivée par défaut : l'activer avec `"central_blue": {"hz": 30, "enabled": true}` dans `simulation.cameras` (voir `examples/configs/four-cameras.json`). Elle est alors transmise dans le flux EVT5 et enregistrée sous l'identifiant `central_blue`. Les anciens flux EVT1 à EVT4 restent limités à trois caméras. En match à deux programmes, `simulation.central_camera_owner: "per_team"` donne à chaque équipe sa propre caméra `central` (la bleue est cette seconde caméra du mât) : voir [docs/dual-team-sensor-symmetry.md](docs/dual-team-sensor-symmetry.md).
- **Espace** met en pause. **R** relance le trajet depuis le départ.
- **V** active des vibrations de démonstration sur les trois caméras. Les amplitudes et les durées sont illustratives.

Le robot est un assemblage de boîtes et de roues. Son enveloppe fait **280 × 300 mm au sol**, soit **1 160 mm de périmètre**, et **240 mm de haut**, caméra comprise. Le règlement général Senior indique **1 200 mm au départ** et **350 mm de hauteur** pour le gabarit usuel. La trajectoire et la rotation des roues sont pilotées par script. Le trajet automatique reste un déplacement scripté.

Chaque robot porte sur son mât un marqueur d'identification : plaque de 100 × 100 × 20 mm, tag ArUco 4×4 de 70 mm, marge blanche de 10 mm et bord aux couleurs de l'équipe de 5 mm. Les identifiants simulés sont 6 pour le robot jaune et 1 pour le robot bleu ; leur attribution réelle dépend de l'organisateur. La plaque est visuelle et ne modifie pas les collisions.

La surface utile de la table mesure **3 × 2 m**. Les bordures extérieures mesurent **70 × 22 mm**. Les 30 pierres sont des boîtes de **320 × 110 × 110 mm** regroupées en dix piles. Les centres des piles sont estimés à partir de la grille de la figure 8. Les positions des caméras sont des poses de démonstration.

## Collisions physiques

Lancer `godot --path . -- --physics` pour piloter avec Z/S en avant/arrière, Q/D en translation latérale et A/E en rotation sur un clavier AZERTY. Les flèches permettent aussi d'avancer, reculer et tourner. Les pierres sont des corps rigides qui tombent, se heurtent et peuvent être poussés par le robot. Les bordures et la table sont solides. **R** recharge la scène et remet les pierres à leur place. **Espace** interrompt le pilotage. La masse de chaque pierre est de 90 g, conformément à la valeur approximative du règlement Eurobot 2027 (§ G.2). La poussée de 12 N est une hypothèse de simulation. Le robot est piloté en vitesse et sa masse n'est pas modélisée.

Les collisions du robot sont limitées au plan de la table et la poussée reste approximative. Les tests de non-régression se lancent avec `godot --headless --path . --script res://tests/collisions.gd -- --physics`.

Les quatre roues suivent une cinématique mécanum idéale : la commande calcule les vitesses de chaque roue, limitées ensemble, puis reconstruit la vitesse de la base. Les commandes peuvent être combinées. Le rayon des roues (42 mm), les positions des axes, la vitesse maximale (0,35 m/s) et la rotation maximale demandée (1,6 rad/s) sont des hypothèses du prototype. Les rouleaux, la traction, les efforts moteurs, la masse du robot et le glissement ne sont pas simulés. Le trajet automatique conserve sa cinématique scriptée.

Tests de cinématique, translation, rotation et poussée latérale : `godot --headless --path . --script res://tests/mecanum.gd -- --physics`.

Pince étudiée dans [la révision REV4](../ROBOT-STONE-LIFT-V3/CONCEPTION/PINCE_INTEGREE_20261127_REV4/CONTRAT_ET_SOURCES.md), avec mors synchronisés, et [l'étude de fermeture par ressorts](../ROBOT-STONE-LIFT-V3/CONCEPTION/PINCE_FINALE.md). C'est une étude de conception à intégrer et valider, les cotes du châssis et les efforts réels restant ouverts. Les deux mors prennent les petites faces d'une pierre de 320 mm de long. Le centre de prise nominal est à 55, 165 ou 275 mm pour les trois niveaux, avec une demi-ouverture de 163 mm pour approcher et 160 mm au contact nominal.

Le mode physique utilise la simulation en temps réel et le pilotage manuel. Il est actuellement distinct du mode `--stream`, dont le rejeu avance à des instants prédéfinis.

## Pince V3 simulée

En mode physique, **H / J / K** placent les mors aux centres nominaux des niveaux 1, 2 et 3 (55, 165 et 275 mm). **O** ouvre la pince, **P** la ferme, et **U** monte le centre à 282,5 mm pour dégager la pierre supérieure. L'état et la hauteur sont affichés en haut à gauche. Orienter la longueur du carton de gauche à droite devant le robot, ouvrir, aligner la pierre au milieu des mors, sélectionner son niveau et fermer. Après saisie, lever, reculer et ouvrir pour la déposer.

Le modèle est une approximation fonctionnelle de la V3 REV4 : il attache temporairement le corps rigide si le carton est correctement aligné entre les mors. Il ne simule pas les efforts de serrage, les ressorts, les transmissions, les frottements des patins ou la déformation du carton. Les mors et la traverse ont des formes de collision simplifiées ; les patins sont visuels. Une pierre portée ne peut pas traverser les autres pierres ni la bordure pendant le déplacement ou la montée. Les dimensions et le périmètre du robot avec pince déployée doivent encore être audités.

Tests de prise sur les trois niveaux : `godot --headless --path . --script res://tests/gripper.gd -- --physics`.

## Trois caméras en direct vers Python

Depuis ce dossier, lancer les deux commandes dans deux terminaux.

```sh
godot --path . -- --stream
python3 camera_stream.py --frames 10
```

Godot écoute sur `127.0.0.1:8765`. Chaque trame regroupe les trois JPEG **640 × 360** issus du même état du robot, avec un numéro et un temps simulé communs. Les noms sont `central`, `lateral` et `robot`. La simulation avance de **1/30 s par trame**. Si Python ou le rendu ralentit, la livraison prend plus de temps et le simulateur conserve les groupes complets. Un seul client peut recevoir à la fois. Chaque connexion redémarre le trajet à la trame zéro.

Le lecteur JPEG ne demande aucune dépendance. Pour récupérer des images BGR avec `frame.bgr(...)`, installer `opencv-python` dans l'environnement de ton script.

```python
from contextlib import closing
from camera_stream import frames

with closing(frames()) as source:
    for frame in source:
        central = frame.bgr("central")
        lateral = frame.bgr("lateral")
        embarquee = frame.bgr("robot")
        # Passer les trois images, frame.frame_id et frame.time_s à la vision.
```

Ajouter `--shake` après `--` pour activer les vibrations simulées, ou `--stream-port=8766` et `--port 8766` côté Python pour changer le port. Dans ce mode, les touches 1–4 changent la vue locale pendant que Python reçoit les trois flux.

## Afficher et enregistrer les détections ArUco

Avec Godot lancé en mode `--stream`, depuis ce dossier :

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python watch_aruco.py
```

La fenêtre affiche les trois caméras côte à côte. Le contour vert indique un tag de pierre `13` du dictionnaire `DICT_4X4_50`. Le nombre affiché compte les tags visibles, puisqu'une pierre peut montrer plusieurs faces. Quitter avec **Q** ou **Échap**.

Pour sauvegarder la mosaïque et les trois vues annotées dans quatre MP4 de 30 secondes :

```sh
.venv/bin/python watch_aruco.py --record captures/aruco-30s --seconds 30
```

Le dossier de sortie doit être nouveau. Ajouter `--no-window` pour enregistrer sans fenêtre. Les quatre fichiers sont écrits à 30 images/s à partir des mêmes 900 trames.

Ajouter `--stats detections.csv` pour sauvegarder le nombre de tags de pierre par vue et par trame. On peut aussi utiliser `--stats` sans enregistrer de vidéo. Pour comparer deux essais, lancer Godot avec puis sans `--shake` et aligner les résultats sur `frame_id`.

Pour combiner vibrations, flou de mouvement et rolling shutter dans les flux :

```sh
godot --path . -- --stream --shake --sensor-effects
```

Le mode capteur rend sept instants autour de chaque trame. Il décale la capture du haut vers le bas sur **20 ms** et intègre **12 ms** d'exposition par ligne, par interpolation entre les rendus. Les trois caméras utilisent ces mêmes réglages de démonstration. La comparaison des détections s'effectue sur les JPEG reçus par Python, avant encodage vidéo.

## Environnement de compétition

Ajouter `--venue` aux options Godot pour placer autour de la table des silhouettes animées, une caméra de captation et des projecteurs à intensité variable. L'animation dépend du temps simulé et se rejoue à l'identique. Exemple avec les effets de caméra :

```sh
godot --path . -- --stream --venue --shake --sensor-effects
```

Le décor et les éclairages sont approximatifs et ne représentent pas une salle mesurée.

## Lidar et deuxième robot

Ajouter `--lidar` active la vue polaire sur le bord de l'écran et transmet les mesures avec les caméras. Le second robot suit une trajectoire scriptée. En mode `--physics`, il dispose d'un corps de collision et pousse les pierres, tandis que le premier robot reste piloté au clavier. Les trajectoires en mode sans physique sont géométriques.

```sh
godot --path . -- --stream --lidar --venue
```

```python
from camera_stream import frames

for frame in frames():
    if frame.lidar is not None:
        # 450 rayons en mètres, 0 = aucune mesure. Angle 0 vers l'avant,
        # angles croissants vers la droite, pas de 360/450 degrés.
        distances = frame.lidar
        timestamp = frame.lidar_time_s
```

Un tour à 10 Hz contient 450 rayons, échantillonnés à 4 500 Hz. Pour les trajectoires scriptées, chaque rayon utilise les positions du robot, du mât adverse et des silhouettes à son instant d'acquisition. `lidar_time_s` indique la fin du tour. Le rayon d'indice `i` correspond à `lidar_time_s - 0.1 + i / 4500` secondes. Le premier tour achevé est disponible à 0,1 s. Avant cela les distances valent zéro. Le dernier tour est transmis avec chaque trame caméra de 30 Hz.

Le faisceau est à 390 mm au-dessus de la table. Le modèle détecte les mâts des caméras fixes, le mât adverse, les silhouettes, les piliers et le trépied. Les bordures de 70 mm et les pierres de 330 mm sont sous le laser. Le mât adverse est une approximation opaque et les éléments qui ne sont pas déclarés comme obstacles lidar restent invisibles. En mode `--physics`, les rayons sont acquis par lots à chaque pas physique, avec les poses présentes à ce pas. Les horodatages des points reflètent ce regroupement : la résolution temporelle est celle du pas physique, et non celle des 4 500 mesures/s supposées.

Les distances sont géométriques et idéales. Le modèle ne simule pas encore l'erreur de distance, la réflectivité, les mesures manquantes, l'inclinaison du faisceau, l'occultation par le mât du robot ni le protocole UART du LD06. La portée de 12 m indiquée par la fiche correspond à une cible de réflectivité 70 %. Les paramètres réels restent à mesurer avant de tirer des conclusions sur la détection.

Tests lidar : `godot --headless --path . --script res://tests/lidar.gd`. [Fiche constructeur LD06](../docs/LDROBOT_LD06_Datasheet.pdf).

Le mât a une embase de 70 mm de côté, son sommet est à 430 mm et l'ouverture autour du capteur mesure 18 mm. C'est une visualisation de principe. L'opacité, la stabilité et la conformité mécanique de l'ouverture restent à valider sur la conception réelle.

## Code de match autonome

Lancer Godot et le programme Python dans deux terminaux depuis ce dossier.

```sh
godot --path . -- --match --venue
.venv/bin/python match_base.py --show
```

Pour voir un trajet autonome avec prise d'une pierre, dépose et retour, lancer `.venv/bin/python match_actif.py --show` après Godot. Ce scénario utilise des coordonnées prédéfinies et la pose exacte fournie par le simulateur dans `status()["odometry"]`. La caméra recherche les tags mais ne pilote pas encore l'approche, et le lidar n'assure pas encore l'évitement. La dépose et son score doivent être contrôlés sur la scène.

Le mode match place le robot jaune dans sa salle du trône et attend la commande Python de départ. Le match dure 100 secondes de temps simulé. Le script de base laisse le robot à l'arrêt dans sa zone afin de viser les 10 points prévus pour un robot entièrement dans son aire d'arrivée. Il lit le flux de la caméra embarquée, détecte les marqueurs 13 et reçoit le lidar, pour observation uniquement dans cette stratégie stationnaire. Le simulateur ne calcule pas encore le score ni le Graal, et le comportement est une première stratégie. L'homologation dynamique exige que le robot sorte de sa zone de départ et valide une action ; ce programme stationnaire ne démontre pas cette exigence.

Pour écrire une stratégie, utiliser `match_api.Robot` et `match_api.sensors` :

```python
from match_api import Robot, sensors

with Robot() as robot, sensors() as source:
    frame = next(source)             # caméras et frame.lidar
    robot.start()                    # départ unique
    robot.gripper("level3")          # level1, level2, level3, lift, open, close
    robot.drive(forward=0.2, right=0.0, turn=0.0)
    frame = next(source)             # frame.bgr("robot"), frame.time_s
    robot.stop()
```

Les vitesses sont normalisées entre -1 et 1 dans le repère du robot. Une commande de déplacement expire après 0,5 seconde réelle et doit être renouvelée. La déconnexion, `stop` ou la fin du match arrêtent la commande des roues. `robot.status()` renvoie le temps du match et l'état de la pince. La fermeture du client appelle `stop`. Le serveur accepte un seul client de commande et un seul client capteurs à la fois.

Le mode match utilise les collisions et la pince du mode physique, avec un lidar acquis par lots à chaque pas physique. Les effets temporels `--sensor-effects` ne sont pas encore pris en charge dans ce mode. Le robot adverse suit une trajectoire scriptée avec collisions physiques simplifiées. Il n'y a pas d'évitement automatique fourni par le serveur. Le code de stratégie doit utiliser ses capteurs pour décider quand s'arrêter.

## Programmes de match en Rust

Le crate `sdk/rust/` reprend la SDK `match_sdk` en Rust : même protocole, mêmes garde-fous. Un programme Rust
peut jouer contre un programme Python. La SDK Python reste la référence. Le starter Rust est la traduction de
`examples/match_starter/main.py`.

```sh
cargo build --release --manifest-path sdk/rust/Cargo.toml --examples
python3 match_supervisor.py sdk/rust/supervisor-mixed.json     # jaune Python contre bleu Rust
```

API, correspondance avec Python et tests : [sdk/rust/README.md](sdk/rust/README.md).

## Match autonome piloté par les capteurs (expérimental)

Le paquet `autonomy/` contient un programme de match qui n'utilise que les informations disponibles sur un robot physique. Il s'appuie sur les codeurs, le gyroscope, la caméra embarquée (ArUco 13), le lidar et le retour de la pince, sans pose exacte ni vérité terrain. Il réalise une prise de pierre, une dépose dans le mur central et un retour en salle du trône. Les commandes, l'architecture, les résultats et les limites sont dans [docs/perception-driven-match.md](docs/perception-driven-match.md).

```sh
python -m autonomy.run --config autonomy/configs/stage_b.json --out runs/b0 --launch-godot
```

## Perception distribuée des balises (expérimental)

Chaque caméra fixe a son propre calculateur (processus `beacons.node`, prévu sur Raspberry Pi). Il analyse ses
images et envoie au robot des observations horodatées, jamais la vidéo. Le flux du robot ne contient alors plus
les caméras fixes. Contrat, interfaces pour le Pi et paramètres de simulation (acquisition, traitement,
publication, réseau, pannes) : [docs/distributed-perception.md](docs/distributed-perception.md). Mesures :
[docs/validation/DISTRIBUTED-PERCEPTION-001.md](docs/validation/DISTRIBUTED-PERCEPTION-001.md).

Le superviseur de match lance les balises des deux équipes (section `beacons`, clés et ports séparés par
équipe) ; la station PAMI reçoit alors les observations et la couverture des balises de son équipe, sans vidéo.

```sh
python -m autonomy.run --config autonomy/configs/dp_distributed.json --out runs/dp1 --launch-godot
python -m beacons.analysis runs/dp1
python -m examples.distributed_perception.full_match --out runs/dp-full   # matchs à deux équipes + PAMI
python -m beacons.resolution_study                                          # 1 à 16 MP (mesures sur l'hôte)
```

## PAMI douve et station d'équipe (expérimental, jaune seulement)

Deux PAMI dans les écuries jaunes, chacun piloté par son propre programme (`pami/`), et une station d'équipe (`team_station/`) qui choisit par radio, pour chaque PAMI, un chemin préparé ou le maintien dans l'écurie. Les décisions sont versionnées et renvoyées jusqu'à leur accusé de réception. La station distingue les zones vues libres, occultées et inconnues. Elle reçoit des observations déjà analysées : celles des balises de son équipe (perception distribuée), ou à défaut celles de ses caméras fixes, sans dépendre du flux vidéo. Sans radio, chaque PAMI garde la dernière décision reçue ou suit son plan embarqué. Géométrie, protocole, choix et limites : [docs/pami-integration.md](docs/pami-integration.md).

```sh
python3 match_supervisor.py examples/pami_match/supervisor-headless.json
.venv/bin/python -m examples.pami_match.series          # matchs nominaux et de stress
```

## Rejouer et exporter une vue

Godot peut exporter les images d'une caméra sans interface, à une cadence fixée. Depuis ce dossier :

```sh
mkdir -p captures
godot --path . --write-movie captures/frame.png --fixed-fps 30 --quit-after 540 -- --camera=robot --clean
```

Utiliser le même nombre de trames et la même cadence pour rejouer la séquence avec `--camera=central` ou `--camera=lateral`. Par défaut, les vibrations sont désactivées. Ajouter `--shake` pour les inclure dans l'export. Cet export produit une seule vue par fichier.

## Sources

- [Eurobot 2027, règlement du jeu](../docs/official/Eurobot-2027/pdf/Eurobot2027_Rules_FR.pdf), § D.2, § D.4, figure 8.
- [Règlement général Senior](../docs/official/Eurobot-2027/pdf/Eurobot_General_Rules_SR_FR.pdf), § F.3, § G.3 et § G.4.
- [Tapis officiel](../docs/official/Eurobot-2027/playmat/table_FINALE_1.0.pdf), rastérisé en 2400 × 1600.
- [Planche officielle des accessoires](../docs/official/Eurobot-2027/playmat/accessoire_FINAL_v3.pdf), utilisée pour la texture du tag.

### Sensor foundations (work in progress)

Preliminary transport-independent Python contracts, frame conversions, and a standalone tick scheduler are described in [docs/sensor-foundations.md](docs/sensor-foundations.md). Experimental mode `--sensor-foundations` supplies cameras, LiDAR, an idealized six-axis IMU and encoder polling through a sensor-only Python adapter. The architecture documentation describes the current limitations and validation.

Final integration results and remaining acceptance gaps: [docs/integration-validation.md](docs/integration-validation.md).

LiDAR physique : configuration, hypothèses et validation préliminaire dans [docs/lidar-fidelity.md](docs/lidar-fidelity.md).

Sensor session recording, replay and integrity checks are documented in [Sensor recording and replay](docs/sensor-recording.md), with measurements in the [validation report](docs/sensor-recording-validation.md).

## Sensor experiment quick start

From the repository root, install Python dependencies with `python3 -m pip install -r requirements.txt` and import the project once with `godot --headless --path . --editor --import --quit`. Use two terminals for live acquisition and recording. All times and rates below are simulation time; recording can run slower than real time.

```sh
# Interactive simulation
godot --path . -- --physics
# Experimental live sensor server; in another terminal: python3 sensor_demo.py
godot --path . -- --sensor-foundations --clean
# Headless experiments (no rendered cameras)
godot --headless --path . -- --sensor-foundations --clean --sensor-config=examples/configs/headless.json
# Standard all-sensor recording, after starting the experimental server
python3 sensor_session.py record /tmp/standard-session --seconds 100
# Hawkeye: launch the server with this config, then run the recorder with the same config
godot --path . -- --sensor-foundations --clean --sensor-config=examples/configs/hawkeye-16mp.json
python3 sensor_session.py record /tmp/hawkeye-session --config examples/configs/hawkeye-16mp.json --seconds 100
# Offline integrity and replay; Godot is not required
python3 sensor_session.py validate /tmp/hawkeye-session
python3 sensor_session.py replay /tmp/hawkeye-session
python3 -m examples.perception --session /tmp/hawkeye-session
# Python tests, including local TCP integration
python3 -m unittest discover -s tests/python -v
RUN_GODOT_INTEGRATION=1 RUN_RECORDING_INTEGRATION=1 python3 -m unittest discover -s tests/python -v
# Complete Godot suite (two tests require a graphical display)
python3 tests/run_godot_regressions.py
# Graphical Python integration tests also require OpenCV
RUN_CAMERA_GRAPHICAL=1 RUN_RECORDING_GRAPHICAL=1 python3 -m unittest discover -s tests/python -v
```

The five complete configuration files in [`examples/configs`](examples/configs) cover fast development, nominal, stress, Hawkeye 16 MP and camera-disabled headless experiments. Supply the same configuration to Godot (`--sensor-config`) and the recorder (`--config`). Use a new session directory for each run. See [recording and replay](docs/sensor-recording.md) and [sensor foundations](docs/sensor-foundations.md) for all options, frames and contracts.

The current simulation assumes 120 Hz physics, 100 Hz IMU and wheel encoders, 10 Hz progressive LiDAR, and three independently scheduled cameras; the Hawkeye reference is a provisional 4624 × 3472 at 10 Hz. Wheel radius, geometry, camera and IMU mounts, encoder resolution, noise, latency, traction and optical parameters are simulation assumptions, not hardware calibration. Measure the actual mounts, intrinsics, distortion, clock offsets, sensor noise and drivetrain response before using these profiles to make hardware performance claims. Profile definitions are in `dynamics_profiles.json`, `lidar_profiles.json` and the configuration files.

Future perception code can consume the `SensorSource` protocol with `SimulationSensorSource` or `ReplaySensorSource`. Measurements include acquisition timestamps, sensor and session identity, frame and calibration identifiers; calibration and frame transforms are described in [sensor foundations](docs/sensor-foundations.md). SQLite sessions contain sensor measurements and calibration; opt-in evaluation ground truth is kept separately and is not yielded by normal replay. The ideal, nominal and stress profiles and per-sensor overrides provide degradation experiments. No localization, fusion or perception algorithm is implied by these interfaces.

See the [finalization validation report](docs/sensor-simulation-finalization.md) for the recorded counts, replay results and remaining limitations.

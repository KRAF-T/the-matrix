# DISTRIBUTED-PERCEPTION-001 : rapport de validation

Cette campagne compare trois façons de localiser le robot :

- **inline** : la localisation actuelle. Les images brutes des caméras fixes arrivent au contrôleur, qui les
  analyse dans sa boucle.
- **distributed** : la localisation distribuée. Un processus par balise analyse ses images et publie des
  observations à travers un réseau émulé.
- **onboard** : capteurs embarqués seuls, comme référence.

Les deux architectures à balises utilisent le même pipeline d'image (`beacons/perception.py`, méthode du plan)
et la même fusion (`beacons/fusion.py`). Seul l'emplacement du traitement change, avec le transport qui va avec.

Interfaces et contrat : [distributed-perception.md](../distributed-perception.md). Données brutes :
[data/distributed-perception-001/](data/distributed-perception-001/), avec `report.json` et, pour chaque run,
`beacon_metrics.json`, `run_config.json` et un extrait de `summary.json`.

> Toutes les mesures viennent de la simulation, sur un seul Mac où tournent Godot, le contrôleur, les deux
> processus de balise et l'émulateur réseau. **Rien n'est validé sur Raspberry Pi.** Le scénario
> `distributed_slowcpu` applique un facteur ×6 supposé sur le temps de traitement ; ce n'est pas une mesure.

## 1. Protocole

- Match complet côté jaune (`full_match`, 3 pierres en mur puis retour, référence 18 points), contre un
  adversaire **inactif** (`--dual-idle`), comme la référence de
  [full-match-strategy.md](../full-match-strategy.md) § 6. Profils capteurs nominaux, `central_camera_owner:
  per_team`. Deux graines (0 et 1) par configuration, soit 28 matchs de 100 s en temps réel.
- Caméras de balise : `central` et `lateral` de l'équipe, en **1920×1080 à 10 Hz**. À 640×360, le tag du robot
  ne fait qu'environ 9 px vu du mât, ce qui explique pourquoi l'ancien code laissait cette voie désactivée.
- Réseau nominal (hypothèse) : 4 ± 2 ms, 0,5 % de pertes, 2 Mbit/s.
- Réseau surchargé (hypothèse) : 60 ± 40 ms, 5 % de pertes plus des rafales Gilbert‑Elliott, 128 kbit/s dont
  96 kbit/s de trafic concurrent, file de 6 ko.
- Perte des balises : les deux calculateurs sont arrêtés de 20 à 50 s, puis le réseau est coupé de 65 à 72 s.
  En inline, les deux caméras sont perdues sur les mêmes fenêtres.
- Glissement des roues : traction 0,5 sur toute la moitié jaune (y ∈ [0 ; 1] m).
- Occultation du robot : image de la balise centrale masquée de 15 à 60 s, de la balise latérale de 30 à 45 s.
  Les balises continuent de publier « regardé, rien vu ».
- La vérité terrain n'est utilisée que par l'évaluation : `GroundTruthProbe` et `beacons/analysis.py`.
- Commande : `python -m beacons.matrix --out runs/dp_matrix --seeds 0 1`, environ 1 h.

Le facteur temps réel mesuré vaut 1,000 à 1,001 ; les latences de l'émulateur, en temps réel, valent donc les
mêmes durées en temps de match.

## 2. Résultats

Erreur de pose : estimation du contrôleur à chaque tick, comparée à la vérité terrain, en mm. Âge :
différence entre l'instant de fusion et l'instant d'exposition de l'image, en temps de match. Moyennes sur
les deux graines ; les maxima sont pris sur les deux.

| Scénario | Architecture | Scores (s0, s1) | Pose moy. | Pose p95 | Pose max | Corrections utilisées | Âge p50 | Âge p95 | Réseau p50 | Débit des observations | Tick moy. | Tick max |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| nominal | onboard | 18, 2 | 12,7 | 21,1 | 29,4 | 0 | – | – | – | – | 10,1 ms | 54 ms |
| nominal | inline | 18, 18 | 2,3 | 7,2 | 21,5 | 1 000 | 31 ms | 61 ms | – | (vidéo : 40 Mbit/s) | 23,3 ms | 491 ms |
| nominal | distributed (publication à 10 Hz) | 18, 18 | 2,0 | 5,8 | 17,5 | 993 | 85 ms | 121 ms | 14 ms | 251 kbit/s | 12,4 ms | 348 ms |
| nominal | distributed, publication immédiate | 18, 18 | 2,1 | 5,9 | 15,7 | 997 | 34 ms | 64 ms | 15 ms | 252 kbit/s | 10,5 ms | 149 ms |
| nominal | distributed, calculateur ×6 + 5 ms | 18, 18 | 2,0 | 5,6 | 25,1 | 997 | 93 ms | 117 ms | 13 ms | 252 kbit/s | 11,1 ms | 210 ms |
| nominal | distributed, ancienne méthode PnP | 10, 10 | 26,4 | 59,2 | 94,8 | 915 | 54 ms | 138 ms | 16 ms | 260 kbit/s | 10,9 ms | 155 ms |
| réseau surchargé | distributed | 6, 8 | 12,4 | 21,0 | 25,1 | **0** | 1 534 ms | 1 699 ms | 1 493 ms | 32 kbit/s | 11,2 ms | 48 ms |
| perte des balises | inline | 13, 6 | 3,5 | 9,5 | 24,4 | 627 | 40 ms | 61 ms | – | – | 13,6 ms | 242 ms |
| perte des balises | distributed | 6, 2 | 3,2 | 9,7 | 22,0 | 623 | 52 ms | 76 ms | 15 ms | 158 kbit/s | 10,5 ms | 162 ms |
| glissement | onboard | 5, 0 | **292,5** | 354,3 | 397,1 | 0 | – | – | – | – | 11,2 ms | 295 ms |
| glissement | inline | 5, 5 | 2,4 | 5,9 | 14,2 | 999 | 41 ms | 61 ms | – | – | 14,3 ms | 198 ms |
| glissement | distributed | 5, 5 | 2,8 | 8,2 | 25,1 | 996 | 48 ms | 116 ms | 15 ms | 252 kbit/s | 10,7 ms | 90 ms |
| occultation | inline | 18, 6 | 4,1 | 9,9 | 26,0 | 549 | 39 ms | 61 ms | – | – | 14,4 ms | 220 ms |
| occultation | distributed | 13, 18 | 3,7 | 9,5 | 16,6 | 546 | 48 ms | 88 ms | 13 ms | 195 kbit/s | 11,3 ms | 171 ms |

Temps de traitement d'une image 1920×1080 par une balise, décodage JPEG compris, mesuré sur le Mac pendant le
match : balise centrale 13,5 ms au p50, 35 ms au p95 et 112 ms au maximum ; balise latérale 11,8 ms au p50 et
28 ms au p95. Le scénario « ×6 + 5 ms » porte ce temps à 59–67 ms au p50.

### Précision de la mesure de balise, indépendamment de la fusion

Mesurée sur 200 images enregistrées par la balise centrale (`record_raw`), comparées à la vérité terrain
(`python -m beacons.compare_methods`, données dans `pnp_vs_plane_200_frames.json`) :

| Méthode | p50 | p95 | Max | Cap p95 | σ annoncé p50 | Erreur ≤ 2σ |
|---|---|---|---|---|---|---|
| PnP (méthode de l'ancien contrôleur) | 20,2 mm | 59,6 mm | 105,9 mm | 2,15° | 4,9 mm | 38 % |
| Plan z = 0,4503 m | 2,0 mm | 3,5 mm | 4,6 mm | 2,09° | 7,1 mm | 100 % |

Dans les matchs, l'erreur p95 des observations utilisées est de 2,3 à 2,8 mm avec la méthode du plan, et de
65 mm avec PnP.

## 3. Analyse

**Précision : le distribué égale l'inline.** En nominal, l'erreur de pose est de 2,0 mm en moyenne et 5,8 mm
au p95 en distribué, contre 2,3 et 7,2 mm en inline et 12,7 et 21,1 mm en embarqué seul. L'âge plus élevé des
observations en distribué (85 ms contre 31 ms au p50) ne dégrade pas la pose. La fusion applique en effet chaque
correction à son instant d'acquisition, puis la reporte sur la pose courante.

**La latence vient surtout de la publication périodique.** Avec une publication à 10 Hz non synchronisée sur
les images à 10 Hz, l'attente avant envoi dépend de la phase entre les deux. Elle reste à peu près constante
pendant un run : environ 0 ms dans le premier essai, 65 ms dans le run s0 de la matrice. En publiant chaque
résultat dès qu'il est prêt, l'âge tombe à 34 ms au p50 (64 ms au p95), au niveau de l'inline. **Recommandation :
publier à chaque résultat, avec un plafond de débit**, plutôt qu'à fréquence fixe.

**La boucle de contrôle est déchargée.** En inline, le contrôleur décode et analyse deux flux 1080p dans sa
propre boucle : 8,6 à 17 ms par image, un tick moyen de 15 à 31 ms au lieu de 10 ms pour une période visée de
20 ms, et des pics jusqu'à 491 ms. En distribué, le tick moyen revient à 10,5–12,4 ms. Les pics restants
(150 à 350 ms) viennent de la concurrence pour le processeur sur la machine unique (rendu Godot et processus de
balise). Sur des calculateurs séparés, ils ne devraient pas exister ; ce point n'est pas vérifié.

**Débit.** Il faut 251 kbit/s d'observations pour deux balises, contre environ 40 Mbit/s de vidéo JPEG
1080p à 10 Hz : 160 fois moins. Le lot JSON fait environ 1,3 ko pour deux observations : notre robot et
l'adversaire.

**Réseau surchargé : dégradation propre, mais balises inutilisables.** Le lien saturé (32 kbit/s utiles,
contre 250 kbit/s offerts) remplit la file : environ 1,5 s d'attente et 1 600 paquets perdus sur 2 000. Les
quelques lots qui arrivent ont plus de `max_age_s = 0,5 s` et sont tous rejetés comme périmés. Le robot
continue alors sur l'odométrie seule, avec la même erreur qu'en embarqué seul (12,4 mm de moyenne), sans
correction fausse. Pour tirer parti des balises sur un tel lien, il faut réduire le volume : encodage compact,
priorité à notre robot, débit adapté. Ce n'est pas implémenté (voir § 4).

**Perte des balises et occultation.** Pendant 30 s sans balise, puis 45 s sans vue de la balise centrale, le
robot revient à l'odométrie. Le p95 de pose monte à environ 10 mm et le maximum à 16–26 mm. Le recalage est
immédiat au retour des observations, sans réacquisition forcée. Les deux architectures se comportent de la
même façon. Dans ces matchs, seule la balise centrale voit notre robot. La balise latérale (coin jaune) ne
détecte que l'adversaire : son occultation n'a donc pas d'effet sur notre pose.

**Glissement des roues : c'est là que les balises comptent le plus.** En embarqué seul, l'erreur atteint 292 mm
en moyenne et 397 mm au maximum. Le robot se croit ailleurs et s'arrête à la mauvaise place (score 5 puis 0).
Avec les balises, inline ou distribuées, l'erreur reste de 2 à 3 mm en moyenne. Le score reste pourtant de 5,
car avec une traction de 0,5 le transport d'une pierre dépasse sa limite de 15 s : c'est un problème de
mobilité, pas de localisation.

**Méthode PnP contre méthode du plan.** L'ancienne estimation PnP de la plaque annonce une incertitude d'environ
5 mm pour une erreur réelle de 20 à 60 mm. L'estimateur suit alors une mesure fausse et trop confiante : erreur
de pose de 26 mm en moyenne et 95 mm au maximum, puis échec à l'alignement dans les deux graines (score 10).
L'intersection avec le plan de hauteur connue supprime ce biais. **C'est ce changement, plus que la
distribution, qui rend les balises utilisables.**

**Les scores sont à lire avec prudence.** Le plan `full_match` se joue à quelques secondes près. Quand la
3ᵉ pierre est posée après environ 81 s (temps relevés dans `releases_s`), le retour de 12 à 14 s ne tient plus
avant l'arrêt à 98 s. On obtient alors une arrivée partielle (5 points au lieu de 10), et parfois le mur est
renversé au retour (scores de 6 ou 2). Cela arrive quelle que soit l'architecture : onboard s1, inline
`beacon_loss` et `occlusion` s1, distributed `beacon_loss` et `occlusion` s0. Le garde-temps de la stratégie
autorise la 3ᵉ pierre sans réserver le temps du retour. Deux graines ne permettent donc pas de classer les
architectures au score. Seuls deux constats sont nets : 8 matchs nominaux sur 8 à 18 points avec balises
(méthode du plan), et l'échec systématique avec PnP.

## 4. Ce qui reste ouvert

- **Banc matériel Raspberry Pi** : temps de capture, de détection et d'estimation à la résolution retenue,
  cadence soutenue, température, synchronisation d'horloge (chrony/PTP) et horodatage à l'exposition. Aucun
  chiffre de ce rapport ne s'applique au Pi.
- **Réseau réel** : mesurer le lien de la salle (RTT, pertes, débit, interférences) et le rejouer dans `netem`.
- **Robustesse en réseau saturé** : encodage compact (environ 60 octets par observation), priorité aux
  observations de notre robot, débit adaptatif, abandon des lots périmés dans la balise.
- **Publication** : passer par défaut à la publication immédiate avec un plafond de débit.
- **Calibration réelle** : la précision du plan (2 à 4 mm) est obtenue avec une calibration parfaite. Il faut
  mesurer l'erreur extrinsèque du mât et la hauteur réelle de la plaque, puis ajuster l'incertitude.
- **Sites de balise** : la balise latérale ne voit pas notre robot sur ce trajet. Il faut étudier le placement
  (`support_a`, `support_b`) pour que deux balises voient le robot.
- **Superviseur à deux programmes** : lancer les balises des deux équipes depuis `match_supervisor.py`. Le runner
  ne le fait aujourd'hui que pour une équipe ; l'isolation des ports est testée séparément.
- **Stratégie** : le garde-temps de `full_match` doit réserver le temps du retour.

## 5. Tests

- `python -m unittest tests.python.test_beacons` : 19 tests sur le contrat (aller-retour, clé ou équipe
  étrangère, altération), le réseau (latence, ordre, pertes, coupure, file pleine), le récepteur (doublons,
  trous, paquets étrangers), la fusion (âge, invalides, repère bleu, réacquisition, modèle adverse) et le
  pipeline (plaque rendue synthétiquement, plan contre PnP, identité adverse).
- `RUN_CAMERA_GRAPHICAL=1 python -m unittest tests.python.test_beacon_ports_integration` : Godot graphique, deux
  équipes et jetons. Un port de balise refuse le jeton adverse et l'absence de jeton. Il ne livre que sa caméra,
  avec la calibration de l'équipe. Les flux des robots ne contiennent plus les caméras de balise. Le test passe.
- `python -m unittest discover -s tests/python` : 165 tests OK (38 ignorés sans simulateur).
  `python3 tests/run_godot_regressions.py` : 62 tests réussis, 0 échec.

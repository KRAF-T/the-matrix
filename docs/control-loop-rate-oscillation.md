# Oscillation des robots quand la boucle de commande ralentit

Constat fait les 19 et 20 décembre 2026 sur la stratégie « pile entière » (`autonomy/stack_match.py`,
`autonomy/configs/stack_fast.json`), en match miroir : les deux robots actifs jouent la même stratégie, avec le
dashboard. Voir aussi [stack-match-strategy.md](stack-match-strategy.md).

## Symptôme

En match solo (`autonomy.run … --godot-arg=--dual-idle`), la stratégie marque 42 points sur trois matchs (4 murs et
le retour). En match miroir, avec la même stratégie et la même config du simulateur (aucune clé ne diffère), elle
ne marque que **5 points pour le jaune et 0 pour le bleu**.

* Dès le premier trajet, chaque robot oscille de ±15 cm autour de son point d'observation de carrière : la
  position estimée du jaune va et vient entre x = 0,2 et 0,5 m autour de la cible (0,37 ; 1,08). Comme il n'est
  jamais immobile, il n'observe pas la pile ; au bout de 25 s, `TARGET_SELECTION exceeded 25.0s`, la pile est
  abandonnée et le même problème recommence sur la suivante.
* Le bleu finit en `SAFE_STOP` à 58 s : sa position estimée est devenue trop incertaine
  (`localization: held 3.0s: sigma_xy=0.088`).
* Une fois l'oscillation corrigée, les arrêts fins restent difficiles : à la dépose, le robot tremble à environ 1 cm
  de sa pose avec de toutes petites commandes, sans rester assez longtemps dans la tolérance
  (`TRANSPORT exceeded 15.0s`).

Les deux programmes ne sont liés par aucun code : chacun est un processus séparé, avec ses ports, son jeton et son
journal (`match_supervisor.py`). Ils partagent la machine et l'instance de Godot.

## Chaîne de causes, dans le code

### 1. La boucle Python attend Godot à chaque tour

`autonomy/controller.py`, lignes 181–236 : chaque tour vide la file des capteurs, appelle la stratégie, puis envoie
**une** commande au simulateur (`self.robot.drive` ou `self.robot.stop`, lignes 216–219). Le commentaire des
lignes 193–194 le dit : un seul aller-retour par tour, dont la réponse porte l'horloge du match. La boucle ne
contient aucune pause.

Cet aller-retour est bloquant : `SimulationConnection.request` (`sensor_foundations/simulation.py`, lignes 33–45)
envoie la ligne JSON puis attend la réponse avec `readline`.

La fréquence de la boucle est donc fixée par le délai de réponse de Godot.

### 2. Godot ne lit les commandes qu'une fois par image affichée

`match_bridge.gd`, ligne 21 : le socket de commande est lu dans `_process`, appelé une fois par image affichée.
Les lignes reçues sont traitées par `handle` (ligne 85) et la réponse part aussitôt (`put_data`, ligne 326). Une
commande arrivée juste après le passage de `_process` attend l'image suivante.

La physique, elle, tourne à part : `Engine.physics_ticks_per_second = tick_hz` (`arena.gd`, ligne 352), avec
`physics_hz: 120` dans la config du simulateur.

### 3. Le nombre d'images par seconde baisse en match miroir

`project.godot` ne règle ni la synchronisation verticale ni le nombre maximal de pas de physique par image. Godot
garde donc ses valeurs par défaut : vsync active, au plus 8 pas de physique par image.

* **Vsync.** Une image ne s'affiche qu'au rafraîchissement de l'écran. Couper la vsync (`--disable-vsync`) fait
  passer le maximum observé de 68 à 96 images/s et la moyenne de 13,1 à 18,7 images/s (tableau ci-dessous).
* **Pas de physique par image.** Avec 120 pas par seconde et au plus 8 pas par image, la physique ne suit le temps
  réel que si Godot tient au moins 15 images/s. Mesure : 13,1 images/s en moyenne donnent 0,84× le temps réel,
  proche du 13,1 × 8 / 120 = 0,87 attendu.
* **Coût d'une image.** En miroir, Godot affiche le dashboard et rend les caméras des deux robots, plus les
  caméras d'angle. Les rendus de caméra ne se font qu'à la demande (`camera_stream.gd`, `UPDATE_ONCE`), mais à
  30 Hz chacun.

### 4. Les réglages rapides supposent une boucle courte

Valeurs du contrôleur de pose (`autonomy/control.py`) et de la stratégie rapide :

* **Gain de position.** `k_pos = 5`. Avec un tour de 36 ms en solo, le produit gain × période vaut 0,18. Avec 133 ms
  en miroir, il vaut 0,67. La commande étant appliquée avec environ une période de retard, la correction dépasse la
  cible à chaque pas : le robot oscille au lieu de converger.
* **Commandes minimales.** Tant que le robot n'est pas dans la tolérance, le contrôleur impose au moins
  `min_speed = 0,015 m/s` et `min_turn = 0,06 rad/s` (`control.py`, lignes 27–28, appliqués lignes 91 et 100). À
  133 ms par tour, cela fait 2 mm et 8 mrad par pas, soit plus que la tolérance des poses fines (1,5 à 6 mm, 6 à
  10 mrad). Le robot saute par-dessus la bande de tolérance.
* **Recalages plus grands.** En miroir, chaque recalage LiDAR corrige en moyenne 4 cm en x (2,5 cm en y), contre
  1,3 cm en solo. Ces sauts relancent le contrôleur. *Hypothèse* : l'odométrie se dégrade parce que la vitesse
  commandée change par à-coups espacés ; le programme traite pourtant tous les échantillons des roues
  (`controller.py`, `pump.drain()`), ce n'est donc pas une perte de données.

## Mesures

Les tours de boucle viennent du compteur `tick` de `metrics.json` (match solo) ou des intervalles entre les lignes
`estimate` du journal (match miroir). Ces lignes ne sont écrites que toutes les 0,05 s de match
(`controller.py`, ligne 34) : en solo elles sous-estiment la fréquence, mais au-delà de 50 ms par tour chaque tour
en écrit une, et l'intervalle mesuré est alors le tour lui-même. Les images par seconde viennent de l'option
`--perf-log=` de `arena.gd` (une ligne par seconde réelle).

| | Solo | Miroir d'origine | Miroir, config du dépôt |
|---|---|---|---|
| Caméras d'angle | oui | oui | non |
| Vsync | active | active | coupée |
| Images/s de Godot (moyenne, min–max) | 59,5 (6–93) | 13,1 (5–68) | 18,7 (3–96) |
| Simulation / temps réel | 1,00 | 0,84 | 1,00 |
| Tour de boucle Python | 35–36 ms (~28 Hz) | 116–133 ms (7,5–8,6 Hz) | ~97 ms (10,3 Hz) |

Pendant les mesures d'images/s du 20 décembre, une série de matchs `hardware_lab`, sans lien avec ces essais,
tournait aussi sur la machine. Les valeurs absolues dépendent donc de la charge ; les écarts entre colonnes restent
nets.

Répartition d'un tour de boucle en solo (`metrics.json`, champ `timing`) :

| Étape | Moyenne |
|---|---|
| `tick` (tour complet) | 35,9 ms |
| `bridge_command` (envoi de la commande et attente de la réponse) | 33,5 ms |
| `strategy` | 0,77 ms |
| `aruco_robot` (détection des tags) | 0,74 ms |
| `lidar` | 0,34 ms |
| `jpeg_decode` | 0,26 ms |

Le calcul Python ne pèse presque rien : la boucle passe l'essentiel de son temps à attendre Godot.

**Point non élucidé.** En solo, Godot tourne à ~60 images/s (une image = 16,7 ms) mais l'aller-retour prend
33 ms, soit deux images au lieu d'une. La raison n'a pas été trouvée dans le code ; *hypothèse* : la réponse écrite
pendant une image n'est envoyée sur le réseau qu'à l'image suivante.

## Correction dans la stratégie

`StackMatchStrategy` mesure la période de sa boucle (moyenne glissante sur les tours de `supervise`). Au-delà de
`reference_period_s = 0,075 s`, chaque `goto` reçoit des limites réduites (événement `rate_adapted` dans le
journal) :

* `k_pos` et `k_yaw` limités à `gain_period_product / période`, soit 0,4 / période ;
* vitesse, accélération et rotation multipliées par `0,075 / période`, sans descendre sous 0,35 m/s, 0,5 m/s² et
  1,2 rad/s ;
* `min_speed` et `min_turn` limités pour qu'un pas de boucle reste dans la moitié de la tolérance de la pose visée.

En dessous de 75 ms, rien ne change. En solo (36 ms par tour), l'adaptation ne joue que lors des pics de latence.

## Réglages du simulateur

Deux réglages réduisent le coût d'une image et accélèrent donc la boucle :

* couper les caméras d'angle : `simulation.cameras.lateral.enabled: false` ;
* lancer Godot avec `--disable-vsync` (option `engine_args` du supervisor).

Les deux sont dans `autonomy/configs/supervisor-stack-mirror.json`, qui s'appuie sur
`examples/configs/stack-fast-mirror.json`.

## Résultats en match miroir

Un match par ligne, sauf mention contraire. Les scores varient beaucoup d'un match à l'autre.

| Configuration | Boucle | Jaune | Bleu |
|---|---|---|---|
| Stratégie sans adaptation | 7,5 Hz | 5 | 0 |
| Adaptation du gain et de la vitesse | 8–9 Hz | 16 | 8 |
| + réduction des commandes minimales | 8–9 Hz | 3 | 21 |
| + caméras d'angle coupées | 10 Hz | 24 | 16 |
| + `--disable-vsync` | 12 Hz | 34 | 29 |
| Config du dépôt (`supervisor-stack-mirror.json`), trois matchs | 10–12 Hz | 26, 21, 21 | 21, 21, 34 |

## Ce qui reste

* **Dépose trop longue.** Dans les deux derniers matchs, les robots dépassent la limite de 10 s de l'état
  `RELEASE` vers 70 s, après leur deuxième mur, et rentrent trop tôt. La dépose finit par un recul puis une rotation
  sur place ; l'étape qui traîne n'a pas encore été identifiée.
* **Retour en salle du trône.** Le robot (44 cm) n'a que ±3 cm de marge dans la salle (50 cm). Une erreur de
  localisation de 4 cm suffit pour que l'arrivée ne compte qu'à moitié, en solo comme en miroir.
* **Pistes côté simulateur, non essayées.** Elles traiteraient la cause au lieu d'adapter la stratégie à une boucle
  lente :
  * répondre aux commandes du pont indépendamment des images affichées, par exemple en lisant le socket dans
    `_physics_process` (120 Hz) ou depuis un thread dédié ;
  * alléger le rendu du dashboard pendant les matchs.

## Suite

Les pistes côté simulateur ont été mises en œuvre et mesurées dans
[control-loop-stability.md](control-loop-stability.md) : lecture du pont à chaque pas de physique avec file de
commandes bornée, rendus caméra sans redessin de la fenêtre, fenêtre plafonnée à 30 Hz. Le contrôleur de pose
est désormais robuste à la période et au retard. La boucle passe de 10–12 Hz à 44 Hz en miroir, sans réduire
les vitesses ni couper de caméra. L'adaptation de la stratégie décrite plus haut (`rate_adaptation`) est
désactivée par défaut.

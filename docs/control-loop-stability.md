# Stabilité de la boucle de commande (CONTROL-LOOP-STABILITY-001)

Suite de [control-loop-rate-oscillation.md](control-loop-rate-oscillation.md). Ce rapport-là adaptait la stratégie
à une boucle lente (8–12 Hz en miroir). Ici on corrige la base temporelle : le simulateur sert les commandes au
rythme de la physique, et non plus de l'affichage. Le rendu des caméras ne redessine plus la fenêtre, et le
contrôleur de pose tient compte de la période et du retard réellement mesurés.

Tout est mesuré en simulation (Godot 4.7.1, GL Compatibility, MacBook M3 Pro, dashboard affiché, caméras des deux
équipes actives). **Rien ici ne valide le comportement du robot réel** : aucune mesure matérielle n'a été faite.

## Résumé

Cinq matchs miroir avant et cinq après, avec la même stratégie de transport de piles (`autonomy/configs/stack_fast.json`)
et la même configuration capteurs (`examples/configs/stack-fast-mirror-nominal.json`, caméras d'angle actives).
« Avant » = branche `fast-stack-match` intacte (8e1722c). « Après » = cette branche, réglages par défaut.

| | Avant (5 matchs) | Après (5 matchs) |
|---|---|---|
| Scores jaune–bleu | 21–21, 34–34, 29–16, 32–29, 29–29 | 42–42, 42–42, 42–37, 42–29, 42–42 |
| Score moyen par robot | 27,4 | 40,6 |
| Boucle de commande, temps simulé, p50 / p95 | 66,7 / 133,3 ms (≈ 15 Hz) | 22,7 / 33,3 ms (44 Hz) |
| Boucle de commande, temps réel, p50 / p95 / p99 | 68 / 160 / 186 ms ¹ | 22,7 / 24,6 / 26,4 ms |
| Aller-retour de commande (RTT), p50 / p95 | 65,5 / 154 ms ¹ | 5,7 / 15,9 ms |
| Âge de la pose utilisée par le contrôleur, p50 / p95 (simulé) | 50 / 83 ms ¹ | 25 / 50 ms |
| Inversions de la commande de translation, par robot et par match (médiane) | 15 (jaune), 13 (bleu) | 0, 0 |
| Temps simulé / temps réel | 0,97 | 1,00 |
| Correction des recalages LiDAR, p50 / p95 (jaune) | 19 / 52 mm | 19 / 42 mm |
| Durée moyenne de TRANSPORT / APPROACH (jaune) | 5,8 / 2,2 s | 3,9 / 0,85 s |

¹ La branche intacte ne journalise ni l'horloge murale par tour ni les allers-retours. Ces lignes viennent de E0
(ci-dessous) : même code de simulation et même contrôleur, instrumentés, nouvelles options coupées et TCP_NODELAY
désactivé. La période simulée de la branche intacte (66,7 / 133,3 ms) concorde avec E0 (p95 133,3 ms).

Les vitesses maximales n'ont pas été réduites, et aucune caméra n'a été coupée. Les deux équipes gardent des
capteurs et des commandes symétriques. La vérité terrain ne sert qu'à l'évaluation (score du superviseur, sonde
d'évaluation du banc), jamais au code de match. Objectif 30 Hz par robot en miroir nominal : **44 Hz mesurés**,
plafonnés par `tick_s = 0,02` du contrôleur.

![scores](control-loop-stability/matches/scores.svg)

**Solo (bleu immobile, sans programme) contre miroir, après correction**, 2 matchs solo et 5 matchs miroir :

| | Solo | Miroir |
|---|---|---|
| Boucle jaune réel, p50 / p95 | 26,9 / 29,3 ms (38,5 Hz) | 22,7 / 24,6 ms (44 Hz) |
| RTT p50 / p95 | 1,9 / 7,0 ms | 5,7 / 15,9 ms |
| Attente verrou `drive` p95 | 2,8 ms | 10,7 ms |
| Âge de la pose p50 / p95 | 8,3 / 25 ms | 25 / 50 ms |
| Inversions de commande (jaune, par match) | 0 | 0 |
| Avant correction, même test solo | 4 inversions par match, période simulée p50 62,5 ms | 15 inversions, 66,7 ms |

Le miroir ne dégrade plus la boucle. La boucle solo est même un peu plus lente, alors que son travail par tour est
plus court (3,6 ms contre 7,8 ms) : le `sleep` de fin de tour dépasse la durée demandée d'environ 7 ms. Hypothèse,
non vérifiée : le thread principal attend le GIL, tenu par le thread lecteur de capteurs (intervalle de
commutation Python de 5 ms). Ce thread passe moins de temps bloqué en solo, où ses requêtes sont plus courtes.
Les deux restent au-dessus de l'objectif de 30 Hz.

## 1. Instrumentation

| Mesure | Où | Comment l'obtenir |
|---|---|---|
| Fréquence réelle et simulée de la boucle, par équipe | `autonomy/controller.py`, événement `loop` à chaque tour (`t` simulé, `wall` monotone) | `--log`, `--metrics` |
| RTT TCP et attente du verrou de `SimulationConnection`, par type de requête | `sensor_foundations/simulation.py` (`TimingStats`) | `MatchRobot.transport_timing()`, résumé `--metrics` |
| Âge de la pose estimée utilisée par le contrôleur | `loop.pose_t` vs `loop.t` | idem |
| Latence de livraison et pertes des capteurs | `controller._track_delivery` (`delivery_ms.<capteur>`, trous de séquence) | idem |
| Réception → application d'une commande, en temps réel et simulé | `match_bridge.gd` (`cmd_apply_ms`, `cmd_apply_sim_ms`, `cmd_queue_ticks`) | `--perf-log=` du simulateur |
| Fréquence physique, intervalle entre pas, durée d'un pas | `arena.gd` (`physics_gap_ms`, `physics_step_ms`, `physics_ticks`) | idem |
| Images, dessins effectifs, rendus forcés (caméras) et leur coût | `arena.gd`, `camera_stream.gd` (`frames`, `draws`, `force_draws`, `force_draw_ms.<tag>`) | idem |
| Intervalle entre deux lectures du socket du pont | `match_bridge.gd` (`bridge_poll_gap_ms.<équipe>`) | idem |

Le journal de performance (`perf_probe.gd`) écrit une ligne par seconde murale, avec n, moyenne, p50, p95, p99 et
max par série. Les scripts `validation/control_loop_matches.py` (lancement), `validation/control_loop_compare.py`
(tableaux) et `validation/control_loop_plots.py` (graphiques) exploitent ces journaux.

## 2. Pourquoi un aller-retour coûtait ~33 ms à 60 images/s

Trois effets s'ajoutent :

1. **Le pont ne lisait le socket qu'une fois par image affichée** (`_process`). Une commande attendait en moyenne
   une demi-image, au pire une image entière (16,7 ms à 60 images/s), avant d'être lue.
2. **La connexion de commande est partagée avec le lecteur de capteurs.** `SensorCache` interroge `sensor_samples`
   toutes les 20 ms sur la même connexion, protégée par un verrou. Une commande `drive` arrivée pendant une
   requête capteurs attend sa fin, donc souvent l'image suivante. Mesure après correction : attente du verrou
   pour `drive`, p50 0 ms et p95 ≈ 10 ms. La requête `sensor_samples` elle-même coûte ≈ 10,7 ms p50 (caméras
   encodées).
3. **TCP_NODELAY n'était pas activé côté Python.** Il l'est désormais (`MATRIX_TCP_NODELAY=0` pour revenir en
   arrière). Son effet propre n'a pas été isolé : E1 l'active en même temps que la lecture en pas physique. Avec un
   échange strict requête/réponse et une seule écriture par requête, Nagle ne devrait retarder que rarement.

À 60 images/s, cela donne une image d'attente pour la commande, plus environ une image derrière la requête
capteurs, soit ≈ 33 ms. En miroir, la fenêtre tombait à ~21 images/s : le RTT montait alors à 65 ms p50 (E0)
et la boucle à 10,5 Hz.

## 3. Simulateur : découpler commandes et rendu

Expériences successives en miroir nominal, un match chacune, avec l'ancien contrôleur pour isoler l'effet du
simulateur :

| | E0 (avant) | E1 + lecture en pas physique | E2 + rendus caméra isolés | E3 + fenêtre à 30 Hz |
|---|---|---|---|---|
| Images/s (fenêtre) | 21,4 | 18,1 | 31,3 | 58,1 |
| Temps simulé / réel | 0,96 | 0,97 | 1,00 | 1,00 |
| Rendus forcés / s | 57,1 | 57,8 | 30,3 | 30,2 |
| Intervalle de lecture du pont p95 | 69,3 ms | 24,8 ms | 16,2 ms | 16,3 ms |
| Boucle jaune réel / simulé | 10,5 / 11,3 Hz | 43,8 / 46,4 Hz | 44,1 / 44,1 Hz | 43,9 / 43,9 Hz |
| Période réelle p50 / p95 / p99 | 68 / 160 / 186 ms | 22,6 / 25,1 / 30,2 | 22,6 / 24,7 / 26,8 | 22,6 / 24,7 / 26,4 |
| RTT p50 / p95 | 65,5 / 154 ms | 8,8 / 23,3 | 6,4 / 18,8 | 6,4 / 17,9 |
| Âge de la pose p50 / p95 | 50 / 83 ms | 25 / 50 | 25 / 41,7 | 25 / 41,7 |
| Attente verrou `drive` p50 / p95 | — | 0 / 8,7 ms | 0 / 10,5 | 0 / 10,5 |
| Réception → application, simulé p95 | 8,3 ms | 8,3 | 8,3 | 8,3 |

![période de boucle](control-loop-stability/matches/loop_period_cdf.svg)

**E1, lecture dans `_physics_process` (`bridge_physics_poll`).** Le pont lit aussi son socket à chaque pas de
physique (120 Hz). Il le fait sur le thread principal, avant les autres nœuds (`process_physics_priority = -10`),
sans thread réseau et sans accès concurrent au SceneTree. Les commandes de mouvement (`drive`, `wheels`, `stop`)
ne modifient plus l'état du robot dès leur lecture. Elles entrent dans une file bornée (8 entrées), horodatée en
temps réel, en temps simulé et en numéro de pas. Elle est appliquée au début du pas suivant, à un instant
physique cohérent : la dernière commande l'emporte, celles qu'elle remplace et celles qui débordent sont comptées.
Ce qui ne change pas :

* les réponses partent toujours tout de suite, avec l'horloge du match ;
* une file reçue avant le départ ou après la fin du match est jetée ;
* une déconnexion vide la file et arrête le robot ;
* le chien de garde (échéance de commande) est conservé ;
* chaque équipe a son pont, sa file et son jeton.

Test : `tests/bridge_motion_queue.gd`.

Le seul passage en pas physique ne suffisait pas : la fenêtre restait à 18 images/s et la simulation à 0,97× le
temps réel. Les rendus caméra coûtaient l'essentiel du temps.

**E2, rendus caméra isolés (`isolate_camera_draws`).** `camera_stream.gd` appelait
`RenderingServer.force_draw()` à chaque capture, pour chaque équipe. Cet appel redessine aussi toute la fenêtre
principale (vue 3D + dashboard) : 57 rendus forcés/s de ~11 ms, soit ~60 % du thread principal. Désormais :

* la fenêtre principale est rendue inactive pendant le rendu forcé : seuls les viewports caméra sont dessinés ;
* les demandes des deux équipes dans un même pas partagent un seul rendu (30/s au lieu de 57) ;
* le contenu des images, leurs instants d'acquisition et leurs fréquences restent identiques.

> **Correction (SIMULATOR-CONSOLIDATION-001).** Désactiver le viewport racine empêchait aussi le rendu des
> viewports caméra : l'image lue était celle de la capture précédente (première image vide, puis un rendu de
> fenêtre de retard). Le rendu forcé coupe désormais les mises à jour de la fenêtre au lieu de la désactiver ; les
> images correspondent de nouveau à l'instant d'acquisition, avec la même cadence (30 rendus forcés/s). Voir
> [validation/SIMULATOR-CONSOLIDATION-001.md](validation/SIMULATOR-CONSOLIDATION-001.md).

**E3, fenêtre plafonnée (`dashboard_hz`).** La fenêtre (vue 3D + dashboard) n'est redessinée qu'à la fréquence
demandée (30 Hz dans les configurations de match), et la vsync est coupée. La physique n'attend donc plus
l'écran. Les caméras ne sont pas touchées.

Défauts retenus : `bridge_physics_poll` et `isolate_camera_draws` activés partout ; `dashboard_hz: 30` dans
`stack-fast-mirror.json` et `stack-fast-mirror-nominal.json`. Ces options sont documentées dans
[MATCH-OPERATIONS-REFERENCE.md](MATCH-OPERATIONS-REFERENCE.md#loop-timing-simulationloop_timing). Un thread réseau
dédié n'a pas été nécessaire : l'intervalle de lecture p95 (16 ms) est désormais dominé par le regroupement des
pas physiques par image (2 pas par image à 58 images/s), et la latence simulée réception → application reste d'un
pas (8,3 ms).

Note : avec `dashboard_hz`, le compteur « fps » du journal compte aussi les images non dessinées. La fréquence
réelle de la fenêtre est `draws/s − force_draws/s`.

## 4. Contrôleur de pose (`autonomy/control.py`)

Le contrôleur précédent supposait une boucle courte et régulière. Il oscillait dès que la période s'allongeait :
gain fixe, freinage sans retard, vitesse minimale imposée près du but. Corrections :

* **Période réelle.** Elle est mesurée à chaque appel (moyenne glissante, jamais inférieure au dernier
  intervalle). Le gain proportionnel est borné par `gain_period_product / période`, ce qui le garde stable à
  8 Hz comme à 60 Hz.
* **Retard compensé.** La commande est calculée sur la pose prédite à l'instant d'application. La prédiction part
  de l'instant de la mesure, avance avec l'historique des commandes envoyées et ne dépasse pas `max_prediction_s`.
  Le freinage anticipe le retard : `v ≤ √((aτ)² + 2ad) − aτ`.
* **Vitesse minimale.** Près du but, elle est plafonnée à ce qui parcourt au plus la moitié de l'erreur en une
  période. Il n'y a plus d'aller-retour autour de la cible.
* **Maintien stable.** Le robot s'arrête dans la tolérance, puis ne repart que si l'erreur dépasse
  `hold_exit_factor` × tolérance, ou si elle reste hors tolérance plus de `hold_exit_s`.
* **Saut de localisation.** Un saut de plus de `jump_m` de la pose estimée (recalage LiDAR) est compté
  (`jumps`). La prédiction repart toujours de la dernière mesure, et la limite d'accélération vectorielle lisse la
  réaction : un recalage ne provoque pas d'à-coup de commande.
* **Pose périmée.** Une pose plus vieille que `stale_pose_s` réduit la vitesse, jusqu'à zéro au double de ce seuil.
* **Limites vectorielles.** L'accélération est limitée sur le vecteur vitesse et non axe par axe, la rotation a sa
  propre limite. Si une roue Mecanum saturerait, la commande entière est réduite, ce qui garde sa direction.
* **Vitesses maximales inchangées.** L'ancienne adaptation au niveau de la stratégie
  (`StackPlanConfig.rate_adaptation`) réduisait vitesses et accélérations quand la boucle ralentissait. Elle est
  désactivée par défaut et reste disponible pour reproduire l'ancien comportement.

Tests unitaires et en boucle fermée : `tests/python/test_control_stability.py` (15 tests).

![commandes avant](control-loop-stability/matches/command_before-mirror.svg)
![commandes après](control-loop-stability/matches/command_after-mirror.svg)

Avant, la commande vx change de signe à l'arrivée (0,12 → −0,04 m/s). Après, le robot arrive à 0,58 m/s et
décélère jusqu'à zéro sans dépasser.

## 5. Banc reproductible, modèle simulé

`validation/control_bench/` modélise le robot (roues Mecanum, accélération et vitesse de roue bornées, retard
d'actionnement), la boucle (fréquence, gigue, pauses) et l'estimateur (bruit, sauts de recalage, âge). Le banc
compare l'ancien contrôleur (`legacy_control.py`, copie conforme) et le nouveau. Il est déterministe et ne
s'exécute qu'en temps simulé.

* 8 manœuvres : positionnement court et long, translation latérale, rotation, manœuvre Mecanum combinée,
  approche précise, pose de dépose, transport de pile.
* 4 fréquences : 8, 15, 30, 60 Hz.
* 4 conditions de retard : idéal, nominal, `laggy` (60 ms ± 30 ms, gigue 50 %), `stalls` (pauses de 250 ms toutes
  les 1,5 s).
* 2 estimateurs : `smooth`, `jumpy` (sauts de recalage de l'ordre de la tolérance).
* 3 profils de transmission : `nominal`, `stress`, `revd`. Rev D (PR #13) n'est pas fusionnée : son profil
  n'existe que dans ce banc, d'après les paramètres de la PR, et n'a pas été essayé dans Godot.
* 3 graines.

En tout, 4 608 essais : [bench.md](control-loop-stability/plant/bench.md).

| Contrôleur | Fréquence | Convergence | Inversions / essai | Dépassement max |
|---|---|---|---|---|
| ancien | 8 Hz | 87 % | 2,5 | 587 mm |
| ancien | 30 Hz | 94 % | 2,0 | 404 mm |
| nouveau | 8 Hz | 90 % | 0,2 | 255 mm |
| nouveau | 30 Hz | 94 % | 0,3 | 280 mm |

| Contrôleur | Retard | Inversions / essai | Dépassement max |
|---|---|---|---|
| ancien | nominal | 1,9 | 277 mm |
| ancien | laggy | 2,9 | 392 mm |
| ancien | stalls | 2,5 | 587 mm |
| nouveau | nominal | 0,2 | 120 mm |
| nouveau | laggy | 0,4 | 192 mm |
| nouveau | stalls | 0,5 | 301 mm |

Avec l'estimateur `smooth`, le nouveau contrôleur converge dans 100 % des essais (l'ancien dans 99 %). Tous les
échecs restants viennent de l'estimateur `jumpy` : la pose estimée saute de plus que la tolérance. C'est le cas de
l'approche précise (tolérance 1,5 mm), où le nouveau contrôleur converge dans 66 % des essais contre 58 % pour
l'ancien, avec 0,3 inversion par essai au lieu de 8,1. Les dépassements maximaux correspondent aux pauses de
250 ms en plein transport, pendant lesquelles le robot garde sa dernière commande. Graphiques de convergence et
de trajectoire : `control-loop-stability/plant/*.svg`.

![convergence, transport de pile](control-loop-stability/plant/convergence_stack_transport_laggy.svg)

## 6. Banc dans Godot

`validation/control_bench/godot_bench.py` lance des matchs de 100 s, dashboard affiché, caméras des deux équipes
actives. Le programme de chaque robot (`godot_maneuvers.py`) enchaîne les 8 manœuvres en boucle, dans le repère
de son équipe, à une fréquence imposée (8, 15, 30, 60 Hz). Le retard `laggy` est injecté côté programme (60 ms
± 30 ms sur commandes et mesures). Deux modes : `dual`, où les deux robots exécutent le banc, et `idle`, où le
robot bleu reste immobile sans programme. La sonde d'évaluation du programme jaune enregistre la vérité terrain
des deux robots dans un fichier séparé ; elle sert à l'analyse, jamais à la commande.

Trois erreurs sont séparées à la fin de chaque manœuvre : estimation → but (ce que voit le contrôleur), vérité →
but (le résultat réel) et vérité → estimation (l'erreur de localisation).

| Condition | Robot | Boucle obtenue (réel = simulé) | Manœuvres | Convergence | Inversions / manœuvre | Erreur estimation → but | Vérité → but | Vérité → estimation | Dépassement max (vérité) |
|---|---|---|---|---|---|---|---|---|---|
| nominal dual 8 Hz sans retard | yellow | 7.7 Hz | 36 | 100 % | 0.08 | 1.9 mm | 8.2 mm | 8.3 mm | 61 mm |
| nominal dual 8 Hz sans retard | blue | 7.8 Hz | 36 | 100 % | 0.06 | 2.8 mm | 39.1 mm | 38.3 mm | 50 mm |
| nominal dual 8 Hz + retard 60±30 ms | yellow | 7.8 Hz | 34 | 100 % | 0.32 | 2.3 mm | 23.7 mm | 22.3 mm | 89 mm |
| nominal dual 8 Hz + retard 60±30 ms | blue | 7.6 Hz | 31 | 100 % | 0.29 | 2.7 mm | 24.7 mm | 25.1 mm | 130 mm |
| nominal dual 15 Hz sans retard | yellow | 14.2 Hz | 37 | 100 % | 0.27 | 2.2 mm | 9.5 mm | 9.9 mm | 84 mm |
| nominal dual 15 Hz sans retard | blue | 14.2 Hz | 36 | 100 % | 0.19 | 2.6 mm | 28.2 mm | 26.9 mm | 61 mm |
| nominal dual 15 Hz + retard 60±30 ms | yellow | 14.2 Hz | 36 | 100 % | 0.11 | 2.7 mm | 12.9 mm | 12.2 mm | 83 mm |
| nominal dual 15 Hz + retard 60±30 ms | blue | 14.0 Hz | 35 | 100 % | 0.11 | 2.4 mm | 29.9 mm | 32.1 mm | 70 mm |
| nominal dual 30 Hz sans retard | yellow | 26.8 Hz | 37 | 100 % | 0.11 | 2.5 mm | 10.9 mm | 10.4 mm | 47 mm |
| nominal dual 30 Hz sans retard | blue | 26.8 Hz | 37 | 100 % | 0.00 | 3.4 mm | 29.9 mm | 30.4 mm | 41 mm |
| nominal dual 30 Hz + retard 60±30 ms | yellow | 25.0 Hz | 36 | 100 % | 0.22 | 2.8 mm | 10.4 mm | 10.2 mm | 98 mm |
| nominal dual 30 Hz + retard 60±30 ms | blue | 24.9 Hz | 36 | 100 % | 0.22 | 2.1 mm | 33.1 mm | 30.4 mm | 68 mm |
| nominal dual 60 Hz sans retard | yellow | 47.4 Hz | 37 | 100 % | 0.14 | 2.9 mm | 10.1 mm | 12.1 mm | 37 mm |
| nominal dual 60 Hz sans retard | blue | 47.1 Hz | 37 | 100 % | 0.00 | 3.4 mm | 30.2 mm | 33.3 mm | 34 mm |
| nominal dual 60 Hz + retard 60±30 ms | yellow | 45.3 Hz | 37 | 100 % | 0.22 | 2.3 mm | 10.2 mm | 10.1 mm | 80 mm |
| nominal dual 60 Hz + retard 60±30 ms | blue | 45.3 Hz | 37 | 100 % | 0.16 | 3.1 mm | 33.7 mm | 32.6 mm | 61 mm |
| nominal idle 8 Hz sans retard | yellow | 7.6 Hz | 37 | 100 % | 0.08 | 2.2 mm | 8.5 mm | 7.7 mm | 46 mm |
| nominal idle 8 Hz + retard 60±30 ms | yellow | 7.6 Hz | 36 | 100 % | 0.19 | 2.5 mm | 25.3 mm | 24.2 mm | 58 mm |
| nominal idle 15 Hz sans retard | yellow | 13.6 Hz | 36 | 100 % | 0.22 | 2.2 mm | 12.3 mm | 11.8 mm | 75 mm |
| nominal idle 15 Hz + retard 60±30 ms | yellow | 13.7 Hz | 37 | 100 % | 0.22 | 2.1 mm | 12.4 mm | 12.2 mm | 100 mm |
| nominal idle 30 Hz sans retard | yellow | 24.9 Hz | 37 | 100 % | 0.11 | 2.7 mm | 11.5 mm | 12.2 mm | 93 mm |
| nominal idle 30 Hz + retard 60±30 ms | yellow | 25.1 Hz | 34 | 100 % | 0.12 | 2.9 mm | 10.5 mm | 8.9 mm | 84 mm |
| nominal idle 60 Hz sans retard | yellow | 46.2 Hz | 37 | 100 % | 0.08 | 3.2 mm | 13.1 mm | 12.5 mm | 28 mm |
| nominal idle 60 Hz + retard 60±30 ms | yellow | 48.4 Hz | 36 | 100 % | 0.19 | 2.5 mm | 18.3 mm | 17.9 mm | 86 mm |
| stress dual 30 Hz sans retard | yellow | 26.9 Hz | 12 | 100 % | 0.25 | 2.7 mm | 170.7 mm | 167.9 mm | 13 mm |
| stress dual 30 Hz sans retard | blue | 26.8 Hz | 4 | 75 % | 1.00 | 3.0 mm | 67.5 mm | 67.2 mm | 0 mm |
| stress dual 30 Hz + retard 60±30 ms | yellow | 25.5 Hz | 12 | 100 % | 0.33 | 3.2 mm | 163.0 mm | 164.9 mm | 26 mm |
| stress dual 30 Hz + retard 60±30 ms | blue | 25.4 Hz | 11 | 91 % | 0.82 | 2.6 mm | 92.5 mm | 92.6 mm | 0 mm |

Tableau complet et trajectoires : [godot/bench.md](control-loop-stability/godot/bench.md).

* **Fréquence imposée et fréquence obtenue.** Demandée à 8, 15, 30 et 60 Hz, la boucle tourne à 7,7, 14,2, 25–27
  et 45–48 Hz. Le programme du banc dort jusqu'à la période suivante, mais le traitement des capteurs (caméras) et
  l'aller-retour prennent une partie de cette période. Temps réel et temps simulé avancent ensemble
  (simulé/réel = 1,00) dans toutes les conditions.
* **Pas d'oscillation persistante.** En profil nominal, chaque manœuvre converge (100 %), à toutes les fréquences,
  avec ou sans retard injecté, avec 0,00 à 0,32 inversion de commande par manœuvre près du but. L'estimation
  arrive à 0,6–6 mm du but, dans la tolérance de chaque manœuvre (approche précise : 0,6 mm pour 1,5 mm).
* **Un robot ou deux.** À configuration identique, le jaune se comporte de la même façon que le bleu soit actif
  (`dual`) ou immobile (`idle`) : même fréquence de boucle, mêmes inversions (0,08–0,32 contre 0,08–0,22), mêmes
  erreurs. Le second robot ne dégrade plus la commande du premier.
* **L'écart au but réel est une erreur de localisation.** Vérité → but et vérité → estimation sont presque égales
  dans toutes les lignes. Le bleu a une erreur de localisation plus grande que le jaune (voir section 7). Les
  dépassements mesurés sur la vérité (28–130 mm) en contiennent une partie.
* **Profil `stress`.** Le contrôleur amène encore l'estimation à ~3 mm du but, mais l'estimation elle-même est
  fausse de 67 à 170 mm. Les roues patinent, l'odométrie croit avancer et les recalages LiDAR la ramènent par sauts,
  ce qui dessine le zigzag de la trajectoire estimée
  ([godot_path_stress_dual_30hz_none_blue.svg](control-loop-stability/godot/godot_path_stress_dual_30hz_none_blue.svg)).
  Le bleu n'enchaîne que 4 manœuvres en 100 s. Le problème est dans l'estimation sous patinage, pas dans la
  boucle de commande.

![trajectoire, 30 Hz, deux robots](control-loop-stability/godot/godot_path_nominal_dual_30hz_none_yellow.svg)

## 7. Ce qui reste

* **Estimation sous patinage (profil `stress`).** Dans Godot, l'erreur de localisation atteint 7 à 17 cm et
  le robot bleu se bloque. À traiter dans l'estimateur : détecter le patinage et pondérer l'odométrie.
* **Localisation, pas commande.** Dans Godot, le contrôleur amène l'estimation à 0,6–5 mm du but, dans toutes les
  tolérances. L'erreur réelle au but (13–35 mm médiane) est presque entièrement l'erreur de localisation. Les
  recalages LiDAR corrigent encore de 2–3 cm p50, et les nudges de prise (`mors bloqués`) viennent de là. Ce sont
  eux qui coûtent un mur au bleu dans deux matchs « après » (37 et 29 points).
* **Asymétrie de localisation bleu / jaune, préexistante.** Dans le banc Godot, l'estimation du robot bleu dérive
  au fil du match : jusqu'à 5° en cap et 9 cm en position, alors que le jaune reste sous 3 cm. En match, les
  corrections de recalage du bleu sont plus grandes que celles du jaune, avant comme après : p50 27,7 vs 19,4 mm
  sur la branche intacte. Les capteurs et commandes restent symétriques dans le code modifié ici. La cause est à
  chercher côté estimateur ou recalage du robot bleu, hors du périmètre de cette mission.
* **Matériel réel.** Aucune mesure sur robot. Le retard et la gigue d'un vrai bus moteur restent inconnus. Les
  paramètres `latency_s`, `max_prediction_s` et `gain_period_product` sont réglés en simulation seulement.
* **Plafond à 44 Hz.** Il est fixé par `tick_s = 0,02` (50 Hz demandés) et par le coût des requêtes capteurs
  (≈ 10 ms). La connexion de commande reste partagée avec le lecteur de capteurs. Une connexion dédiée
  supprimerait l'attente du verrou (p95 ≈ 10 ms), mais changerait le protocole du SDK.
* **Tests préexistants en échec, inchangés.** Godot : `gripper_stack`. Intégration (`RUN_GODOT_INTEGRATION=1`) :
  `test_barrier_disconnect_and_permissions`, `test_two_processes`, `test_two_starter_programs_use_assigned_ports`.
  Ces trois échouent déjà sur `fast-stack-match`. `test_simulator_crash_leaves_recoverable_incomplete_capture`, en
  échec sur la base, passe ici. Ce test est probablement instable.

## Correction annexe

`supervisor_bridge.gd` limitait une ligne du superviseur à 1 kB. Le détail du score final (`show_result`) dépasse
cette taille : Godot coupait alors la connexion et le match finissait sans score (« final score unavailable
(ConnectionResetError) »). La limite passe à 16 kB.

## Reproduire

```bash
# matchs miroir instrumentés (après) et sur la branche intacte (avant)
.venv/bin/python validation/control_loop_matches.py --label after-mirror --runs 5
.venv/bin/python validation/control_loop_matches.py --label before-mirror --runs 5 --root ../the-matrix-fast-stack --legacy-program
.venv/bin/python validation/control_loop_matches.py --label after-solo --mode idle --runs 2
# expériences E0–E3 (options du simulateur une à une)
MATRIX_TCP_NODELAY=0 .venv/bin/python validation/control_loop_matches.py --label e0 --runs 1 --godot-arg=--bridge-physics-poll=0 --godot-arg=--isolate-camera-draws=0 --godot-arg=--dashboard-hz=0
# tableaux et graphiques
.venv/bin/python validation/control_loop_compare.py before-mirror after-mirror
.venv/bin/python validation/control_loop_plots.py
# banc modèle (≈ 10 s) et banc Godot (≈ 2 min par condition)
.venv/bin/python -m validation.control_bench.run_bench --out docs/control-loop-stability/plant --seeds 3
.venv/bin/python -m validation.control_bench.godot_bench run --label after --rates 8 15 30 60 --delays none laggy --modes dual idle --profiles nominal
.venv/bin/python -m validation.control_bench.godot_bench analyse --label after --plots
# tests
.venv/bin/python -m unittest discover -s tests/python
.venv/bin/python tests/run_godot_regressions.py
```

Les résultats bruts vont dans `runs/` (non versionné). Les tableaux et graphiques de ce rapport sont dans
`docs/control-loop-stability/`.

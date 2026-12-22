# Benchmark de la simulation par lots (SIMULATION-BATCH-SCALE-001)

Tableaux complets : [`batch-benchmark-data/`](batch-benchmark-data/) (rapports par campagne, CSV par match,
comparaisons). Conception et limites : [`SIMULATION-BATCH-SCALE.md`](SIMULATION-BATCH-SCALE.md).

> **Mesures antérieures aux correctifs de départ et de balises.** Les divergences rapportées plus bas venaient pour
> une part de l'ordre des requêtes `start`, et le temps de calcul des balises y était nul en horloge virtuelle. L'état
> actuel de la reproductibilité est dans [`SIMULATION-BATCH-SCALE.md`](SIMULATION-BATCH-SCALE.md), section 4.5.

## 0. Conditions de mesure — à lire avant les chiffres

* **Une seule machine** : Apple M3 Pro, 12 cœurs, 36 Go, macOS, Godot 4.7.1 (rendu Metal), Python 3.12, numpy 2.5.5,
  opencv 4.14.0.94, commit `301e7a49` + modifications non commitées (`git_dirty` enregistré dans chaque
  `campaign.json`).
* **Machine partagée** : une autre session lançait ses propres matchs en parallèle. La charge au démarrage des campagnes
  est dans les tableaux (« host load », 4,5 à 13,4). **Les chiffres de débit à 8 workers (charge 13) et le rendement
  sont donc pessimistes et non reproductibles à l'identique.**
* **Pas de Linux, pas de GPU dédié, pas de Docker** : Docker non lancé, donc ni serveur CPU-only (llvmpipe), ni serveur
  GPU, ni image mesurés. Tout ce qui suit est macOS. Les recommandations serveur (§6) en sont **extrapolées**.
* Statistiques : 10 répétitions (PAMI) ou 3 répétitions (caméras) d'une seule graine par scénario. Les écarts sur 3
  répétitions n'ont aucune puissance statistique ; ils sont donnés à titre indicatif.
* Aucune stratégie n'a été modifiée. La stratégie « pile » (`autonomy.program`, `stack_fast`) est **chaotique en
  elle-même** (voir §3) : elle ne sert pas à valider un déterminisme, seulement à mesurer des coûts et des distributions.

## 1. Audit initial (temps réel, référence)

Match miroir « pile » complet (deux équipes, 6 caméras, lidar, IMU, encodeurs), vue principale dessinée :

| grandeur | valeur mesurée |
|---|---|
| durée murale / simulée | 102,5 s pour 100 s (facteur 0,97, imposé par l'horloge murale) |
| CPU (utilisateur+système, arbre complet) | 117,9 s par match (~1,15 cœur) |
| RSS crête | 474 Mo |
| rendu caméra (`force_draw` isolé) | 14,9 ms par image, 30 images/s simulées, **≈ 44 s par match (≈ 43 % de la durée)** |
| pas physique moyen | 6 ms (temps réel, inclut les attentes de trame) |
| GPU | non mesuré séparément (Metal intégré) |

Le coût dominant est le rendu des images caméra aux instants planifiés, pas la physique.

## 2. Passage à l'échelle — sans caméra (PAMI + station + robot inerte)

Dix répétitions de la même graine (11), scénarios nominal et « radio dégradée » (perte 0,3, doublons 0,3, gigue 0,3 s).
Campagne `pami-validation-v2` (horloge virtuelle) ; temps réel : `pami-validation-v1`.

| config | workers | matchs ok | matchs/h | accélération | rendement | CPU-s / match | matchs / cœur-h | durée / match | charge hôte |
|---|---|---|---|---|---|---|---|---|---|
| virtuel | 1 | 20/20 | 57,9 | 1,00 | 1,00 | 43,9 | 82,0 | 62,0 s | 4,5 |
| virtuel | 2 | 20/20 | 113,1 | 1,95 | 0,98 | 43,8 | 82,1 | 63,4 s | 6,1 |
| virtuel | 4 | 20/20 | 217,4 | 3,75 | 0,94 | 45,3 | 79,5 | 65,9 s | 9,7 |
| virtuel | 8 | 20/20 | 318,6 | 5,50 | 0,69 | 51,9 | 69,4 | 76,9 s | 13,4 |
| temps réel | 4 | 20/20 (*) | 142,0 | — | — | 42,5 | 84,7 | 101,0 s | 7,4 |

(*) deux matchs avaient été classés « échec » à tort : le superviseur imprimait un texte d'état sans fin de ligne
collé à l'événement JSON final, que l'analyseur ne lisait pas. Score et trace étaient complets. L'analyseur est corrigé
(`batch/runner.py`) et les deux résultats ont été re-dérivés (champ `repaired`).

Lecture :
* Un match sans caméra coûte ~44 CPU-s, ~0,7 cœur moyen, 276 Mo. L'horloge virtuelle le fait tourner à **1,6× le temps
  réel** (62 s au lieu de 100 s) à CPU égal.
* Le rendement est ≥ 0,94 jusqu'à 4 workers ; à 8 workers il tombe à 0,69 avec la charge de l'autre session (charge 13,4
  sur 12 cœurs) — à ne pas lire comme une limite du lanceur.
* Aucun pas forcé (`forced_steps` = 0) sur toutes les campagnes.

### Parallélisme sans dégradation des résultats

| comparaison à `virtual_w1` | Δ score jaune | Δ score bleu | Mann-Whitney p | traces physiques identiques | chronologies de décision identiques |
|---|---|---|---|---|---|
| w2, w4, w8 × (nominal, radio dégradée) | 0,00 | 0,00 | 1,000 | **10/10 dans les 6 cas** | 5/10 à 8/10 |

* Scores (20–10) et **trajectoires physiques** (hash de la trace à 20 Hz : poses des deux robots, PAMI, hash des pierres,
  collisions) sont **identiques** pour tous les workers, y compris à 8 : le parallélisme ne dégrade rien de ce qui est
  mesuré ici.
* Écart de position maximal : 0,000 mm entre répétitions virtuelles ; **jusqu'à 61,8 mm (PAMI)** entre répétitions
  en temps réel, première divergence à 0,01–0,03 s.
* **Réserve** : les journaux de décision ne sont pas tous identiques (2 à 4 chronologies distinctes sur 10 répétitions
  ; avant correction de l'ordre d'arrivée des messages radio : 7 à 10 distinctes). La différence résiduelle est le
  décalage d'**un à deux ticks** de la première ligne de journal d'un PAMI par rapport au démarrage dans une partie
  des essais (`t` = 0,0 ou 0,0167 s) ; la trace physique n'en est pas affectée. Cause non élucidée. Libérer les
  processus un par un (`virtual_clock.ordered`, campagne `pami-ordered`) ne l'a **pas** supprimée (3 et 2 chronologies
  distinctes) et coûte ~12 % de débit : l'option est conservée, marquée expérimentale.

## 3. Pile complète avec caméras

Campagne `mirror-validation` (graine 1, 3 répétitions, 1 worker, nominal) :

| profil | fidélité | durée/match | sim/mur | CPU-s/match | RSS | score jaune / bleu (moy. ± σ) | traces distinctes / 3 |
|---|---|---|---|---|---|---|---|
| `reference` | référence (temps réel, vue dessinée) | 102,5 s | 0,97 | 117,9 | 474 Mo | 42,0 ± 0,0 / 38,7 ± 5,8 | 3 |
| `realtime_noview` | caméras de référence, vue non dessinée | 102,6 s | 0,97 | 118,3 | 474 Mo | 42,0 ± 0,0 / 39,3 ± 4,6 | 3 |
| `virtual_noview` | caméras de référence, horloge virtuelle | 146,1 s | 0,68 | 130,7 | 476 Mo | 39,3 ± 4,6 / 37,7 ± 7,5 | 3 |
| `virtual_threads1` | idem, 1 thread BLAS/OpenCV | 143,2 s | 0,70 | 127,7 | 475 Mo | 39,3 ± 4,6 / 39,3 ± 4,6 | 3 |
| `virtual_cam15hz` | **RÉDUIT** : caméras à 15 Hz au lieu de 30 | 118,5 s | 0,84 | 94,3 | 472 Mo | 39,3 ± 4,6 / 34,3 ± 2,5 | 3 |

Constats, sans extrapolation :
1. **La référence n'est pas reproductible elle-même** : 3 traces distinctes sur 3 répétitions en temps réel (première
   divergence à 0,03 s, écarts de position jusqu'à 1,34 m), scores jaune 42/42/34 selon l'essai. La dispersion des scores
   en horloge virtuelle (± 4,6 / ± 7,5) est du même ordre que celle de la référence (± 0 / ± 5,8) ; rien ne permet
   d'affirmer une différence avec n = 3.
2. **L'horloge virtuelle avec caméras n'est pas reproductible** (3 traces distinctes sur 3, première divergence
   0,75 s à 39,7 s selon le profil) et elle est **plus lente que le temps réel** (0,68 contre 0,97) pour un CPU un peu
   supérieur (+11 %). Les barrières de lockstep sont séquentielles et chaque pas attend l'écriture des images ; le
   rendu caméra (≈ 44 s/match) n'est pas réduit. **Pour les campagnes avec caméras, sur cette machine, l'horloge
   virtuelle n'apporte ni gain de débit ni reproductibilité.** Le temps réel sans vue principale suffit.
3. Ne pas dessiner la vue principale (`render_main: false`) ne change pas le coût mesuré ici (118,3 vs 117,9 CPU-s) :
   la vue principale ne coûte presque rien sur cette machine (rendu Metal). Sur llvmpipe elle coûterait vraisemblablement
   davantage — **non mesuré**.
4. Réduire les caméras à 15 Hz fait baisser le CPU de 28 % (94,3 vs 130,7 s) et la durée de 19 %, mais c'est un autre
   capteur : les scores (jaune 39,3 ± 4,6 ; bleu 34,3 ± 2,5) ne sont pas distinguables de la référence avec n = 3, ce
   qui ne prouve pas l'équivalence. Profil à n'utiliser qu'étiqueté, pour des tests de non-régression larges.
5. Limiter les threads des contrôleurs : aucune différence mesurable (127,7 vs 130,7 CPU-s).

À 4 workers (virtuel, nominal + stress, 3 répétitions chacun) : 6 matchs en 386 s → 55,9 matchs/h (rendement 0,48
vs 1 worker ; charge 6,5), 165 CPU-s/match, 187 s/match, aucun pas forcé. Le scénario `stress` donne des scores très
bas (jaune 5,0 ± 0,0 ; bleu 1,7 ± 2,9) : une autre distribution, pas un défaut du lanceur. Le rendement dégradé à 4
workers avec caméras montre que le rendu GL (un contexte par processus Godot) est le point de contention, pas le
lanceur — hypothèse cohérente avec les mesures, non isolée.

Isolation (221 matchs de ces campagnes, tous `ok`) : aucun échec de port, aucun processus orphelin à balayer
(`leftover_processes_killed` = 0 sur les 221), répertoires disjoints, résultats indépendants du nombre de workers.

## 4. Sources de coût et leviers (mesurés)

| levier | effet mesuré | fidélité |
|---|---|---|
| mode sans caméra (PAMI/station) + horloge virtuelle | 1,6× plus rapide que le temps réel, 44 CPU-s | sans objet (pas de caméra) |
| horloge virtuelle avec caméras | 0,68× (plus lent) | identique |
| pas de vue principale | aucun gain mesurable (Metal) | identique |
| caméras 15 Hz | −28 % CPU, −19 % durée | **réduite** |
| 1 thread BLAS/OpenCV | aucun | identique |
| transport d'images en mémoire partagée, moins de copies | non implémenté | — |
| enregistrement vidéo | désactivé par défaut | — |

## 5. Ce que ces mesures ne montrent pas

* Aucune mesure Linux (llvmpipe, GPU NVIDIA) ni dans un conteneur.
* Pas de comparaison entre plateformes ; aucune identité bit à bit n'est affirmée en dehors de « même machine, même
  binaire, mêmes réglages » pour les traces physiques sans caméra.
* n = 3 pour toutes les mesures avec caméras ; une seule graine ; pas de campagne de 100 matchs.
* Charge hôte variable (autre session).

## 6. Recommandation de dimensionnement (extrapolée, à confirmer sur la machine cible)

Règles dérivées des mesures ci-dessus (matchs par heure ≈ cœurs × 3600 / CPU-s × rendement) :

| type de campagne | CPU-s/match mesurés | RAM / worker | débit visé : 1000 matchs/h |
|---|---|---|---|
| sans caméra (PAMI, station, tests de physique), horloge virtuelle | 44 (0,7 cœur moy.) | ~0,3 Go | ≈ 14 cœurs à rendement 1,0 ; ≈ 20 cœurs à rendement 0,7 |
| pile complète avec caméras (rendu Metal mesuré) | 118–165 | ~0,5 Go | ≈ 33–46 cœurs à rendement 1,0 ; ≈ 50–65 à 0,5–0,7 |

* Prévoir `workers ≈ nombre de cœurs physiques`, pas plus : au-delà, le rendement chute (0,69 à 8 workers chargés sur 12
  cœurs). Garder de la marge pour Godot (un cœur par match avec caméras).
* Pour les caméras sur serveur sans GPU, **le rendu logiciel (llvmpipe) n'est pas chiffré** : le rendu Metal/GPU intégré
  coûte 14,9 ms par image ; llvmpipe sera plus lent et consommera plusieurs threads par match
  (`LP_NUM_THREADS`, avec `workers × LP_NUM_THREADS ≤ cœurs`). Avant d'acheter, mesurer 1 match avec
  `RENDER_MODE=cpu` sur la machine cible avec `batch/campaigns/mirror-validation.json`.
* RAM : 0,3 à 0,5 Go par worker ; 2 Go par worker avec marge suffit.
* Stockage : ~2 Mo/match PAMI et ~11 Mo/match caméras (trace compressée, journaux, perf) ; l'enregistrement vidéo
  reste désactivé. Les 221 matchs de ces campagnes occupent 670 Mo.
* Pour la recherche (balayages de paramètres sans caméra) : horloge virtuelle, un worker par cœur.
* Pour des campagnes avec caméras : temps réel, `render_main: false`, un worker par cœur ; analyser en distribution
  (au moins 10 à 30 matchs par scénario), pas en répétition exacte.

## 7. Coût CPU et GPU, match complet à caméras, 1 / 2 / 4 / 8 workers

Décembre 2026, stratégie « pile entière » en miroir, scénario nominal, vue principale non dessinée
(`render_main: false`), graines 201–208. Commit `ff42734`. Les mesures antérieures des sections 1 à 6 sont
antérieures à deux corrections (la vue principale était redessinée à 30 Hz quand la configuration avait
`dashboard_hz` ; attente murale des images) et ne se comparent pas directement.

Reproduire : `python -m batch.scaling batch/campaigns/mirror-cameras.json --out runs/s --profiles virtual_noview
realtime_noview --min-tasks 2`, puis `python -m batch.campaign run runs/s/wN.json --out runs/s/wN --workers N`.

Mac : M3 Pro, 12 cœurs, 36 Go, GPU Metal. Conteneur : même machine, VM Docker arm64, 12 vCPU, 7,7 Gio,
llvmpipe (`LP_NUM_THREADS=2`), sans GPU. La machine n'était pas vide (charge 3 à 8, dont d'autres conteneurs dans la
VM). Sur Mac, les deux horloges tournaient dans la même campagne.

Débit = workers × 3600 / durée moyenne d'un match.

| Plateforme, horloge | Workers | Matchs ok | Durée/match (s) | Matchs/h | CPU-s/match | Cœurs | RSS crête (Mo) | GPU % | Score jaune |
|---|---|---|---|---|---|---|---|---|---|
| Mac GPU, virtuel | 1 | 2/2 | 102 | 35 | 113 | 1,1 | 439 | 14 | 34, 42 |
| Mac GPU, virtuel | 2 | 2/2 | 114 | 63 | 126 | 1,1 | 439 | 11 | 42, 42 |
| Mac GPU, virtuel | 4 | 4/4 | 119 | 121 | 132 | 1,1 | 435 | 18 | 34–42 |
| Mac GPU, virtuel | 8 | 8/8 | 182 | 158 | 181 | 1,0 | 384 | 53 | 34–42 |
| Mac GPU, temps réel | 1 | 2/2 | 102 | 35 | 107 | 1,1 | 457 | 14 | 42, 42 |
| Mac GPU, temps réel | 2 | 2/2 | 102 | 71 | 112 | 1,1 | 467 | 15 | 34, 42 |
| Mac GPU, temps réel | 4 | 4/4 | 103 | 140 | 121 | 1,2 | 463 | 33 | 34–42 |
| Mac GPU, temps réel | 8 | 8/8 | 110 | 262 | 128 | 1,2 | 599 | 70 | **0–21, un 42** |
| llvmpipe, virtuel | 1 | 1/1 | 586 | 6,1 | 1148 | 2,0 | 588 | – | 42 |
| llvmpipe, virtuel | 2 | 2/2 | 597 | 12 | 1155 | 1,9 | 602 | – | 34, 42 |
| llvmpipe, virtuel | 4 | 4/4 | 735 | 20 | 1401 | 1,9 | 592 | – | 34–42 |
| llvmpipe, virtuel | 8 | 8/8 | 1261 | 23 | 1707 | 1,4 | 578 | – | 34–42 |
| llvmpipe, temps réel | 1 | 1/1 | 547 | (invalide) | 1081 | 2,0 | 556 | – | **5** |
| llvmpipe, temps réel | 2 | 2/2 | 577 | (invalide) | 1138 | 2,0 | 557 | – | **5** |
| llvmpipe, temps réel | 4 | 4/4 | 724 | (invalide) | 1410 | 1,9 | 552 | – | **5** |
| llvmpipe, temps réel | 8 | **1/8** | 549 | (invalide) | – | – | 549 | – | **5** |

GPU % est mesuré pour toute la machine, pas par match.

Lecture :

* **Le temps réel en parallèle n'est pas fidèle au-delà d'un certain nombre de workers** : à 8 sur le Mac le facteur
  temps réel reste à 0,91 mais les scores s'effondrent. Le facteur temps réel seul ne suffit donc pas à valider une
  campagne. Jusqu'à 4 workers, les scores restent dans la plage du cas à 1 worker (peu d'échantillons).
* **En virtuel les scores restent dans la même plage jusqu'à 8 workers**, au prix d'une durée plus longue. Les traces,
  elles, ne sont pas identiques (voir SIMULATION-BATCH-SCALE 4.4).
* **llvmpipe coûte environ 10 fois plus de CPU** par match que le Mac avec GPU, et n'est utilisable qu'en virtuel. En
  temps réel les matchs se terminent mais avec 5 points : le résultat ne vaut rien. À 8 workers, 7 matchs sur 8
  échouent (Godot ne répond pas au superviseur en 2 s).
* Dimensionnement indicatif, à confirmer sur la machine cible : llvmpipe, virtuel, 4 workers pour 12 vCPU
  (≈ 20 matchs/h) ; aller à 8 n'ajoute que 15 % de débit.

## 8. Balises, PAMI et station en parallèle

`batch/campaigns/distributed.json`, 2 workers, Mac : 4/4 matchs ok, ports et répertoires distincts. Temps réel : ≈106 s
par match (facteur 0,93–0,94), virtuel : ≈243 s (0,41). Les deux répétitions virtuelles diffèrent (18-6 et 23-18).

## 9. Campagne sur le code de match final (`coord_stack`, graines 101–110)

`batch/campaigns/final-match.json` : les huit scénarios du banc MATCH-COORDINATION-001 (balises des deux équipes,
PAMI, station, lien d'intention), 10 graines jamais utilisées par ce banc, horloge virtuelle, Mac, 4 workers.

**Code exécuté** : merge local, non poussé, de cette branche (`ff42734`) et de `match-coordination-001` (`0d440f8`,
PR 21 **non fusionnée** dans `main` au moment de la mesure). La campagne ne tourne pas sans ce banc :

```bash
git merge origin/match-coordination-001      # conflit dans match_supervisor.py : garder les deux côtés, child_env en dernier
python -m batch.campaign run batch/campaigns/final-match.json --out runs/final --workers 4
```

80/80 matchs terminés, 0 pas forcé, ≈ 261 s par match.

| Scénario | Matchs | Score jaune moyen | Écart-type | Min–max | Score bleu moyen |
|---|---|---|---|---|---|
| `idle` | 10/10 | 51,0 | 2,0 | 47–52 | 10,0 |
| `mirror` | 10/10 | 44,5 | 2,5 | 42–47 | 42,0 |
| `blocker` | 10/10 | 38,2 | 2,4 | 31–39 | 0,0 |
| `net_saturated` | 10/10 | 47,8 | 4,6 | 39–52 | 10,0 |
| `net_interrupted` | 10/10 | 51,0 | 2,0 | 47–52 | 10,0 |
| `slip` | 10/10 | 28,0 | 6,2 | 16–36 | 10,0 |
| `manip_fail` | 10/10 | 48,1 | 4,9 | 39–52 | 10,0 |
| `beacon_loss` | 10/10 | 47,9 | 6,1 | 31–52 | 10,0 |

Répétition de la graine 101 (8 scénarios, même charge) : **7 traces physiques identiques sur 8**, scores identiques
sur 8 ; `mirror` diverge. Ce n'est pas une preuve de reproductibilité (une seule répétition, même machine, même charge).
Ces scores ne se comparent pas à ceux du rapport de coordination, mesurés en temps réel.

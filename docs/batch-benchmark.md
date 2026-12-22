# Benchmark de la simulation par lots (SIMULATION-BATCH-SCALE-001)

Tableaux complets : [`batch-benchmark-data/`](batch-benchmark-data/) (rapports par campagne, CSV par match,
comparaisons). Conception et limites : [`SIMULATION-BATCH-SCALE.md`](SIMULATION-BATCH-SCALE.md).

> **Quelles mesures sont à jour.** Les sections 2 (tableau principal), 7, 8 et 9 ont été refaites sur le commit publié
> `8f44aac` (checkout propre, `git_dirty: false`), après tous les correctifs. Les sections 1 et 3 à 6 sont
> **antérieures** (commit `301e7a49` + modifications locales) : vue principale redessinée à 30 Hz, attente murale des
> images, temps de calcul des balises nul, ordre des requêtes `start` non fixé. Elles sont gardées pour l'historique.
> Reproductibilité : [`SIMULATION-BATCH-SCALE.md`](SIMULATION-BATCH-SCALE.md), section 4.5.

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

Commit `8f44aac`, `batch/campaigns/pami-validation.json`, horloge virtuelle, graine 11, scénarios nominal et « radio
dégradée » (perte 0,3, doublons 0,3, gigue 0,3 s), 10 répétitions chacun. Mac M3 Pro, 12 cœurs.

| workers | matchs ok | matchs/h | accélération | CPU-s / match | durée / match | RSS crête | traces physiques distinctes / 10 | chronologies de décision distinctes / 10 (nominal, radio) | charge hôte |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 20/20 | 68 | 1,00 | 38 | 52,5 s | 282 Mo | 1 | 1, 1 | 4,0 |
| 4 | 20/20 | 254 | 3,72 | 41 | 56,3 s | 282 Mo | 1 | **3, 5** | 5,3 |

* Scores (20–10) et trajectoires physiques (trace à 20 Hz) identiques sur les 40 matchs, 1 et 4 workers.
* **Les journaux de décision des PAMI et de la station ne sont pas tous identiques à 4 workers** (écart d'une ou deux
  entrées) ; ils le sont à 1 worker. La trace physique n'en est pas affectée. Cause non élucidée.
* Aucun pas forcé.
* Ancienne comparaison avec le temps réel (commit antérieur, non refaite) : 101 s par match à 4 workers, et jusqu'à
  61,8 mm d'écart de position entre répétitions.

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

Commit `8f44aac`, stratégie « pile entière » en miroir, six caméras, scénario nominal, vue principale non dessinée,
graines 201–208 (au moins deux matchs par point, un seul pour llvmpipe à 1 worker).

Reproduire : `python -m batch.scaling batch/campaigns/mirror-cameras.json --out runs/s --profiles virtual_noview
realtime_noview --min-tasks 2`, puis `python -m batch.campaign run runs/s/wN.json --out runs/s/wN --workers N`.

Mac : M3 Pro, 12 cœurs, 36 Go, GPU Metal. Conteneur : même machine, VM Docker arm64, 12 vCPU, 7,7 Gio, llvmpipe
(`LP_NUM_THREADS=2`), sans GPU. La machine n'était pas réservée. Débit = workers × 3600 / durée moyenne d'un match.

| Plateforme, horloge | Workers | Matchs ok | Durée/match (s) | Matchs/h | CPU-s/match | Cœurs | RSS crête (Mo) | GPU % | Score jaune |
|---|---|---|---|---|---|---|---|---|---|
| Mac GPU, virtuel | 1 | 2/2 | 102 | 35 | 114 | 1,1 | 469 | 17 | 34, 42 |
| Mac GPU, virtuel | 2 | 2/2 | 108 | 67 | 122 | 1,1 | 455 | 18 | 34, 42 |
| Mac GPU, virtuel | 4 | 4/4 | 118 | 122 | 131 | 1,1 | 404 | 16 | 34–42 |
| Mac GPU, virtuel | 8 | 8/8 | 180 | 160 | 179 | 1,0 | 405 | 59 | 26–42 |
| Mac GPU, temps réel | 1 | 2/2 | 103 | 35 | 109 | 1,1 | 469 | 17 | 42, 42 |
| Mac GPU, temps réel | 2 | 2/2 | 102 | 70 | 113 | 1,1 | 466 | 14 | 42, 42 |
| Mac GPU, temps réel | 4 | 4/4 | 103 | 140 | 122 | 1,2 | 465 | 28 | 34–42 |
| Mac GPU, temps réel | 8 | 8/8 | 106 | 273 | 139 | 1,3 | 601 | 79 | **0–13, un 42** |
| llvmpipe, virtuel | 1 | 1/1 | 548 | 6,6 | 1073 | 2,0 | 583 | – | 42 |
| llvmpipe, virtuel | 2 | 2/2 | 575 | 13 | 1117 | 1,9 | 582 | – | 42, 42 |
| llvmpipe, virtuel | 4 | 4/4 | 731 | 20 | 1395 | 1,9 | 591 | – | 34–42 |
| llvmpipe, virtuel | 8 | 8/8 | 1298 | 22 | 1752 | 1,3 | 583 | – | 27–42 |

GPU % est mesuré pour toute la machine, pas par match. llvmpipe en temps réel n'a pas été refait : la mesure
antérieure (`ff42734`) donnait des matchs sans valeur (5 points) et 7 échecs sur 8 à 8 workers.

Lecture :

* **Le temps réel en parallèle n'est pas fidèle au-delà d'un certain nombre de workers** : à 8 sur le Mac les scores
  s'effondrent alors que chaque match garde presque sa durée. Le facteur temps réel ne suffit pas à valider une campagne.
* **Mac, horloge virtuelle : la trace physique d'une graine est la même à 1, 2, 4 et 8 workers** (graines 201 et 202 ;
  203 et 204 à 4 et 8). Comparaison sur la trace à 20 Hz, pas tick par tick.
* **llvmpipe n'est pas reproductible** : la graine 201 diverge à 4 workers (34-34 au lieu de 42-42), la 202 à 8.
* llvmpipe coûte environ 10 fois plus de CPU par match que le Mac avec GPU. Sur 12 vCPU, 4 workers ≈ 20 matchs/h ;
  8 n'ajoutent que 12 %.

## 8. Balises, PAMI et station en parallèle

`batch/campaigns/distributed.json`, commit `8f44aac`, Mac, horloge virtuelle, graine 202, 4 répétitions à 1 worker puis
4 à 4 workers : **8/8 matchs identiques tick par tick** (19 canaux, 120 009 entrées), score 18-18, aucun pas forcé,
230 à 310 s par match. La mesure en temps réel (≈ 106 s par match) date d'un commit antérieur et n'a pas été refaite.

## 9. Campagne sur le code de match final (`coord_stack`, graines 101–110)

`batch/campaigns/final-match.json` : les huit scénarios du banc MATCH-COORDINATION-001 (PR 21, fusionnée : balises des
deux équipes, PAMI, station, lien d'intention), horloge virtuelle stricte, Mac, commit `8f44aac`.

```bash
python -m batch.campaign run batch/campaigns/final-match.json --out runs/final --workers 4
```

80/80 matchs terminés à 4 workers, 0 pas forcé, ≈ 260 s par match (0,39 fois le temps réel), 55 matchs/h,
≈ 1,1 Go de RSS crête par match.

| Scénario | Matchs | Score jaune moyen | Écart-type | Min–max | Score bleu moyen |
|---|---|---|---|---|---|
| `idle` | 10/10 | 50,2 | 3,0 | 44–52 | 10,0 |
| `mirror` | 10/10 | 43,9 | 5,6 | 31–52 | 42,0 |
| `blocker` | 10/10 | 39,0 | 0,0 | 39 | 0,0 |
| `net_saturated` | 10/10 | 49,4 | 4,6 | 39–52 | 10,0 |
| `net_interrupted` | 10/10 | 46,8 | 8,1 | 31–52 | 10,0 |
| `slip` | 10/10 | 25,5 | 7,1 | 10–36 | 10,0 |
| `manip_fail` | 10/10 | 51,0 | 2,1 | 47–52 | 10,0 |
| `beacon_loss` | 10/10 | 46,6 | 6,9 | 32–52 | 10,0 |

### Reproductibilité : 1 contre 4 workers, graines 101–103

Comparaison tick par tick (`python -m batch.divergence`, 19 canaux, ≈ 116 000 entrées par match) :

| Scénarios | Matchs comparés | Résultat |
|---|---|---|
| `idle`, `mirror`, `blocker`, `net_interrupted`, `slip`, `manip_fail`, `beacon_loss` | 21 | **21 identiques** |
| `net_saturated` | 3 | **3 divergents** (première commande différente du robot jaune aux ticks 711–762 ; un score change, 52-10 contre 44-10) |

`net_saturated` (liens à 16 kbit/s, protocole compact, débit de publication adaptatif) **n'est pas reproductible**, même à
nombre de workers égal : deux répétitions de la graine 101 à 1 worker divergent aussi (tick 714).
Sur les graines 101 et 103, les rapports de réception qui pilotent le débit adaptatif des balises jaunes arrivent à des
instants virtuels différents dès ≈ 1,1 s de match, bien avant l'écart sur la commande. La cause de ce décalage n'est
pas identifiée. Ces scores ne se comparent pas à ceux du rapport de coordination, mesurés en temps réel.

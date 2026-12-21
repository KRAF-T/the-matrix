# MATCH-COORDINATION-001 — rapport comparatif (finalisation)

Matchs complets (balises, PAMI, station, ports fixes, ~106 s réels chacun), lancés **strictement l'un après l'autre**.
Score = score total de l'équipe jaune (robot + PAMI). Comparaison **appariée** : même graine, même scénario, seule la
stratégie change ; intervalle de confiance = bootstrap à 95 % de la différence moyenne. Rejouer : voir
[match-coordination.md § 5](../match-coordination.md). Données brutes : `docs/validation/data/match-coordination/`.

| Campagne | Code | Graines | Matchs | Rôle |
|---|---|---|---|---|
| Initiale (`campagne-initiale-report.*`) | `538d54a` | 11–13 | 72 | première version, 3 graines : **obsolète** |
| A (`campagne-A/`) | `64c38a2` | 11–20 | 120 | graines de calibration ; a révélé 3 régressions |
| **Finale** (`campagne-final/`) | `coord_stack` : `9792514` (commit final) ; `ref_stack` : même stratégie de référence, inchangée | **21–30** | 60 + 60 | résultat de référence |
| Ablations (`ablations/`) | `9792514` | 21–25 | 20 | contribution de chaque brique, scénario bloqueur |

> **Résumé honnête.** Le seul gain **reproductible** est le scénario adversaire bloqueur : **+22,2 points** en moyenne
> (10 victoires sur 10, IC [+17,8 ; +26,0]), retour complet en zone 10/10 contre 3/10. Dans tous les autres
> scénarios, la différence n'est pas distinguable de zéro (IC contenant 0) : la stratégie coordonnée n'améliore pas le
> score médian du nominal, et on ne démontre pas non plus qu'elle le dégrade. Le critère « gain médian mesurable »
> n'est donc atteint que sur le bloqueur.

## 1. Campagne finale (graines 21–30, 10 paires par scénario)

| Scénario | Médiane réf → coord | Moyenne réf → coord | Retours complets réf → coord | PAMI = 10 réf → coord | Diff. moyenne appariée | Vict./égal./défaites | IC 95 % |
|---|---|---|---|---|---|---|---|
| blocker | 13 → **39** | 15,0 → 37,2 | 3/10 → **10/10** | 0/10 → 0/10 | **+22,2** | 10/0/0 | [+17,8 ; +26,0] |
| slip | 20,5 → 23 | 21,6 → 23,4 | 6/10 → **10/10** | 1/10 → 4/10 | +1,8 | 5/1/4 | [−3,9 ; +7,5] |
| beacon_loss | 47 → 47 | 45,4 → 46,6 | 9/10 → 10/10 | 4/10 → 4/10 | +1,2 | 3/5/2 | [−1,7 ; +3,9] |
| manip_fail | 52 → 49,5 | 48,7 → 49,2 | 10/10 → 10/10 | 6/10 → 6/10 | +0,5 | 2/7/1 | [−1,9 ; +2,9] |
| idle | 49,5 → 49,5 | 49,0 → 47,9 | 10/10 → 10/10 | 5/10 → 6/10 | −1,1 | 2/5/3 | [−3,9 ; +1,5] |
| net_interrupted | 49,5 → 47 | 48,4 → 46,8 | 10/10 → 10/10 | 6/10 → 6/10 | −1,6 | 1/6/3 | [−4,8 ; +1,6] |

`mirror` et `net_saturated` n'ont pas été rejoués à 10 graines (3 graines seulement dans la campagne initiale, sans
écart net) : aucune conclusion à leur sujet. Le score minimal du coordonné sur `idle` est 39 (42 pour la référence) :
la stratégie n'est pas plus robuste dans le nominal.

### Ce que les retours complets montrent
- **Bloqueur** : 10/10 contre 3/10. Cause du défaut d'origine, mesurée : le test de blocage du LiDAR (boîte alignée sur les
  axes autour du volume balayé, vitesse d'anticipation = vitesse *commandée* jusqu'à 0,66 m/s alors que le pont sature à
  0,35 m/s) faisait tenir le robot pour une piste à ~0,75 m, en diagonale au-delà du coin de la boîte. Le test est
  maintenant la **distance de la piste au volume réellement balayé** (opt-in `lidar.swept_zone`, désactivé pour la référence) ;
  la protection frontale reste intacte (tests : piste frontale bloque toujours ; piste en diagonale ne bloque plus).
  Le cap d'arrivée (−π/2) n'a pas été modifié : le bord de table est à y = 1,5 et la zone de départ à y = 1,32.
- **Slip** : 10/10 contre 6/10 **après** la vérification d'arrivée (§ 3). Avant elle, sur les mêmes graines, le coordonné ne
  revenait complètement que 3/10 fois.

## 2. Campagne A (code `64c38a2`, graines 11–20) : régressions constatées puis corrigées

| Scénario | Diff. moyenne appariée | Vict./égal./défaites | IC 95 % |
|---|---|---|---|
| blocker | +25,2 | 10/0/0 | [+23,6 ; +26,0] |
| beacon_loss | +0,1 | 4/3/3 | [−3,0 ; +3,0] |
| idle | −0,8 | 1/7/2 | [−2,9 ; +1,0] |
| net_interrupted | −2,4 | 0/7/3 | [−4,8 ; 0,0] |
| manip_fail | **−3,0** | 0/5/5 | [−5,4 ; −1,1] |
| slip | **−4,2** | 2/2/6 | [−9,1 ; +1,2] |

Cause des régressions (relevée dans les journaux) : l'échelle de durée (moyenne exponentielle) montait à 1,3–1,45
après un seul cycle lent et la table sous-estimait les trajets courts ; le directeur abandonnait alors le 4e mur que la
référence réussit (cycle de référence ≈ 19,3 s, 4e dépôt ≈ 75 s). Correctifs : échelle = médiane des 3 derniers rapports,
table recalibrée (cycle 18,88 s + 1,06 s/m, 148 cycles), surcommande de décollage par axe sous patinage. Vérifiés sur
d'**autres** graines (21–30) : manip_fail +0,5, net_interrupted −1,6, slip +1,8 ; plus aucune différence
significativement négative. Les −1 à −2 résiduels ne sont pas distinguables du bruit à 10 paires, et je ne les déclare pas nuls.

## 3. Retour sous patinage : cause trouvée, correctif, effet

Mesure sur la graine 21 avec la trace d'évaluation (vérité terrain, **utilisée seulement pour diagnostiquer**, jamais par
la stratégie) : à 67,4 s l'estimation dit y = 1,357 m alors que le robot est réellement à ≈ 1,17 m ; un recalage LiDAR
ramène l'estimation à la vérité peu après, quand le robot est déjà passé en `SAFE_STOP` (« arrivé, estimé entièrement
dedans : vrai »). Résultat : 16 cm trop court, arrivée 5 au lieu de 10, alors qu'il restait plus de 30 s.
Correctif (`verify_arrival`) : attendre 1,2 s, revérifier l'empreinte estimée et l'écart à la pose (< 3 cm), se
ré-approcher (≤ 3 fois, jamais sous 4 s de la fin). Même graine après correctif : arrivée 10. Campagne : 10/10 retours.
Limite : le score moyen en slip n'est pas amélioré de façon significative (IC [−3,9 ; +7,5]) ; les murs perdus à cause du
patinage ne sont pas récupérés. Le délai de 18 s d'ALIGNMENT reste le principal gaspillage sur ce scénario.

## 4. Ablations (scénario bloqueur, graines 21–25)

| Stratégie | Médiane | Moyenne | Retours complets |
|---|---|---|---|
| `ref_stack` | 23 | 18,0 | 3/5 |
| `abl_time` (temps seul) | 13 | 14,0 | 0/5 |
| `abl_time_pami` (+ PAMI) | 13 | 13,0 | 0/5 |
| `abl_lidar` (référence + zone balayée seule) | 13 | 14,0 | 1/5 |
| `abl_dynamic` (tout sauf zone balayée et récupération du patinage) | 29 | 30,0 | 1/5 |
| `coord_stack` (tout) | 39 | 36,4 | **5/5** |

Écarts appariés à `ref_stack` : `coord_stack` +18,4 [+12,8 ; +24,0] ; `abl_dynamic` +12,0 [+6,0 ; +20,0] ;
`abl_time_pami` −5,0 [−9,0 ; −1,0] ; `abl_time` −4,0 ; `abl_lidar` −4,0. Lecture : la sélection dynamique d'objectifs
apporte l'essentiel des points (+12) ; la zone balayée ne vaut rien seule mais, combinée aux objectifs dynamiques, donne le
retour complet (5/5 contre 1/5) et ~+7 points. Le temps seul et le LiDAR seul n'apportent rien. 5 graines : indicatif.

## 5. Critères d'acceptation

| Critère | Résultat |
|---|---|
| Gain médian de score | **Démontré sur le bloqueur uniquement** (+22 ; 10/10). Ailleurs non distinguable de 0. |
| Plus de retours complets en zone | **Oui** : bloqueur 3 → 10/10, slip 6 → 10/10 ; autres scénarios 9–10/10 des deux côtés. |
| Moins de blocages PAMI causés par notre robot | Robot propre dans un couloir PAMI à 85 s : 9/60 matchs coordonnés (finale), contre 15/60 pour la référence (campagne B) ; campagne A : 5/60 contre 16/60. |
| 10 points PAMI quand deux douves accessibles | **Pas systématique** : 4–6 matchs sur 10 selon le scénario, comme la référence ; PAMI = 5 vient d'un PAMI arrêté sur obstacle près de sa douve (non attribué à notre robot). |
| Pas de départ prématuré | Aucun PAMI en mouvement avant 85,25 s sur les 300 matchs des campagnes A, B et finale. |
| Fraîcheur des intentions | Âge = `now − horodatage d'émission` ; promesse rejetée si le robot est immobilisé/attend/relocalise/abandonne, σ > 10 cm, pas d'heure de dégagement, dégagement avant l'émission, ou horodatage futur (> 0,5 s). Tests unitaires. |
| Points PAMI seulement avec PAMI | `MATRIX_PAMI_TEAM` fixé par le superviseur ; sans PAMI : pas de bonus du directeur, pas d'exposition, pas d'intention. Tests unitaires. |
| Pas de régression d'évitement | Protection frontale du LiDAR non désactivée (tests dédiés) ; Godot : § 7. |
| Pas de fuite de vérité terrain | Audit étendu à `autonomy/coordination/` ; la trace d'évaluation n'a servi qu'au diagnostic (§ 3), hors boucle de décision. |

## 6. Reproductibilité : même graine ≠ même match

Cause mesurée : le simulateur tourne en **temps réel** à côté des contrôleurs, sans verrouillage. Deux `coord_stack/idle/s11`
ont eu 3043 et 3141 itérations de contrôle, un p95 du pont de 60 ms, des trajectoires qui divergent dès 6,3 s (13 mm) et des
délais de transition jusqu'à 4 s, avec les mêmes décisions et le même score (52). Les graines figent le simulateur, les PAMI
et le bruit réseau, pas le temps d'exécution. Outil : `python -m examples.match_coordination.divergence DIR_A DIR_B`.
D'où les 10 répétitions et les intervalles ci-dessus ; aucune modification de la physique ni du simulateur pour y remédier.

## 7. Tests (commit final `9792514`)

- Python : `python -m unittest discover -s tests/python` → 310 tests, OK, 42 ignorés (dont 52 dans `test_match_coordination.py`).
- Godot : `tests/run_godot_regressions.py` → **62 réussis, 0 échec** (lancé deux fois). `dual_collisions`, qui échouait avec un
  écart de 1,026 m lors d'un essai antérieur (aussi sur le code d'origine), passe ici ; non rejoué assez pour le dire stable.

## 8. Limites connues

- Hors bloqueur, aucun gain de score démontré ; les écarts de −2 à +2 sont dans la variabilité (n = 10 paires).
- Slip : retours 10/10, mais score moyen +1,8 non significatif ; l'alignement sous patinage reste lent.
- `mirror` et `net_saturated` non rejoués à 10 graines ; `coord_full` non requalifié ; durées `stone_*` aux valeurs par défaut.
- Ablations à 5 graines seulement.
- Les graines 21–30 ont servi à valider les correctifs de la campagne A puis à régler le dernier (vérification d'arrivée) : elles ne sont pas strictement vierges pour ce dernier correctif.

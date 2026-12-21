# MATCH-COORDINATION-001 — rapport comparatif

72 matchs complets (balises, PAMI, station, ports fixes, ~106 s réels chacun), lancés l'un après l'autre.
Données brutes : `docs/validation/data/match-coordination/report.{md,json}` ; rejouer : voir
[match-coordination.md § 5](../match-coordination.md). Score = score total de l'équipe jaune (robot + PAMI).
Comparaison **appariée** : même graine, même scénario, seule la stratégie change.

> **Résumé honnête.** Sur les 24 paires `ref_stack` / `coord_stack` (grille finale), la différence médiane est 0 et la
> moyenne +1,2 point. Le seul gain net et reproductible est le scénario adversaire bloqueur (13 → 29 sur les 3 graines).
> Ailleurs les écarts (−15 à +10) sont du même ordre que la variabilité d'un match à l'autre : **une même graine ne
> redonne pas exactement le même match** (ex. `coord_stack` `beacon_loss` s13 : 31, 47, 47, 47 selon les relances ;
> `idle` s11 : 52, 44, 52, 52, 47). Le critère « gain médian mesurable » n'est donc **pas démontré** hors bloqueur, et
> il faudrait bien plus de répétitions (≥ 10 par cas) pour trancher. Sur `full` : 2 graines seulement.
>
> Après ce premier rapport, deux corrections ont été ajoutées pour les trois paires en régression :
> limite de 2 saisies (au lieu de 3) et abandon d'un cycle qui a déjà échoué une saisie et dépasse 1,5 × la durée nominale
> (`cycle_budget_factor`). Elles ont corrigé `beacon_loss` s13 (31 → 47) et `slip` s13 (5 → 13–18) en relance isolée, mais
> la grille complète rejouée ensuite montre d'autres paires en baisse (`net_saturated` s13 47 → 39, `beacon_loss` s13 47 → 39,
> `net_interrupted` s11/s12 −8) : bruit de relance ou effet réel de cette règle, **non départagé**.

## 1. `ref_stack` → `coord_stack`, par graine (grille finale ; jaune total)

| Scénario | s11 | s12 | s13 | Médiane réf → coord | Retours complets réf → coord | PAMI = 10 réf → coord |
|---|---|---|---|---|---|---|
| idle | 52 → 47 | 47 → 52 | 47 → 47 | 47 → 47 | 3/3 → 3/3 | 1/3 → 1/3 |
| mirror | 52 → 52 | 42 → 42 | 42 → 42 | 42 → 42 | 3/3 → 3/3 | 1/3 → 1/3 |
| blocker | 13 → **29** | 13 → **29** | 13 → **29** | 13 → **29** | 0/3 → 0/3 | 0/3 → 0/3 |
| net_saturated | 47 → 52 | 44 → 52 | 47 → 39 | 47 → 52 | 3/3 → 3/3 | 1/3 → 2/3 |
| net_interrupted | 52 → 44 | 52 → 44 | 47 → 47 | 52 → 44 | 3/3 → 3/3 | 2/3 → 2/3 |
| slip | 13 → 23 | 28 → 13 | 13 → 18 | 13 → 18 | 1/3 → **0/3** | 1/3 → 1/3 |
| manip_fail | 52 → 44 | 47 → 52 | 42 → 47 | 47 → 47 | 3/3 → 3/3 | 1/3 → 2/3 |
| beacon_loss | 47 → 52 | 52 → 44 | 47 → 39 | 47 → 44 | 3/3 → 3/3 | 1/3 → 2/3 |

## 2. Critères d'acceptation

| Critère | Résultat |
|---|---|
| Gain médian de score | **Non démontré** hors bloqueur (+16). Voir résumé. |
| Plus de retours complets en zone | **Non** : slip 1/3 → 0/3 sur la grille finale (2/3 sur la première), blocker 0/3 → 0/3. Les autres : 3/3 des deux côtés. |
| Moins de blocages PAMI causés par notre robot | PAMI = 10 : net_saturated, manip_fail et beacon_loss 1/3 → 2/3 ; idle, mirror, slip inchangés. Faible effectif. |
| 10 points PAMI quand deux douves sont réellement accessibles | Atteint dans 2 cas sur 3 en idle/net_saturated/manip_fail/beacon_loss ; **pas** à chaque fois (s13 idle : 5). Cause non élucidée (voir § 4). |
| Pas de départ prématuré | Aucun départ avant 85,25 s dans les 72 matchs (`first_motion_s` des PAMI). |
| Pas de régression d'évitement | Le LiDAR est appelé en dernier dans `supervise`, inchangé ; non-régression Godot : voir § 5. |
| Pas de fuite entre équipes | Canal d'intention signé avec une clé par équipe ; audit « pas de vérité terrain » étendu à `autonomy/coordination/`. |
| Comportement dégradé sans perception explicite | `beacon_loss`, `net_interrupted` : § 4 de la doc. |

## 3. Contribution de chaque brique (ablations, graines 11–12)

| Scénario | `abl_time` (temps seul) | `abl_time_pami` (+PAMI) | `coord_stack` (+objectifs dynamiques) |
|---|---|---|---|
| idle | 52 | 52 | 52 |
| mirror | 47 | 47 | 52 et 42 |
| net_saturated | 44 | 45,5 | 44 et 52 |
| blocker | 18 | 15,5 | 29 |

Sur 2 graines et ces 4 scénarios, c'est la sélection dynamique d'objectifs qui apporte le gain sur bloqueur ;
la gestion du temps seule n'améliore pas nettement le nominal. Les écarts sur `mirror` et `net_saturated` restent
dans la dispersion d'une graine à l'autre (2 graines ne permettent pas de les départager).

## 4. Limites connues

- **Adversaire bloqueur** : 29 contre 13, mais le robot ne revient toujours pas en zone (0/3). Dans le cas relevé,
  le retour se termine avec le cap d'arrivée orienté vers l'adversaire (arrivée à −π/2) ; le LiDAR bloque la marche
  arrière à cause d'une piste située sur le côté, même si le mouvement s'en éloigne. La cause est dans le test
  de blocage du LiDAR et le cap d'arrivée (déjà présents dans la référence) ; je ne les ai pas modifiés pour ne pas
  toucher à l'évitement. Piste : orienter le robot dans le sens de la marche pendant `RETURN`.
- **Variabilité** : même graine ≠ même match (voir résumé). Les régressions isolées vues sur la première grille ne se reproduisent pas toutes ; d'autres apparaissent. À trancher avec plus de répétitions.
- **PAMI = 5 sur un cas nominal** (`idle` s13, avant et après) : le PAMI proche s'arrête sur un obstacle
  (`below_min_range`) près de sa douve ; vu aussi sur un premier run `coord_stack` idle s11 qui, relancé, a donné 10.
  Variabilité physique non attribuée à notre robot.
- **Durées** : la table (`measured_durations.json`) vient de 6 matchs `ref_stack` (24 cycles) ; les jambes `stone_*`
  restent aux valeurs par défaut (aucun échantillon suffisant). `coord_full` est donc moins bien calibrée.
- **Alignement sous patinage** : le délai de 18 s de la machine à états reste le principal gaspillage ; seul le
  garde anti-blocage et la correction d'échelle l'atténuent.
- 3 graines par cas pour `stack`, 2 pour `full` et les ablations : les médianes sont indicatives.

## 5. Tests

- `tests/python/test_match_coordination.py` (32 tests) : couloirs, durées, directeur (valeur souple des couloirs),
  codec et émetteur d'intention, source d'intention de la station (aller-retour UDP), report du robot propre
  (`defer_own_robot` : jamais d'adversaire reporté, rien sans message frais), câblage des stratégies.
- Audit « pas de vérité terrain » étendu à `autonomy/coordination/*.py`.
- Suite Python complète : 290 tests, 1 échec attendu tant que rien n'est commité
  (`test_*: Python sources not added to git`), 42 ignorés.
- Godot : `gripper`, `collisions` passent. `dual_collisions` échoue avec un écart de 1,026 m **à l'identique sur le code
  d'origine** (copie de référence) : non causé par cette branche. `dual_gripper_contention` : sortie sans erreur.
  Les 62 tests Godot n'ont pas tous été rejoués.

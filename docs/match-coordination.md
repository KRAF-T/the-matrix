# Coordination du match (MATCH-COORDINATION-001)

Ce document explique l'architecture ajoutée au code de match pour gagner des points de façon plus régulière :
gestion du temps, choix conditionnel des objectifs, coordination robot ↔ PAMI. Les mesures sont dans le
[rapport de validation](validation/MATCH-COORDINATION-001.md). Tout est **déterministe, observable et modifiable
par l'équipe** : aucun LLM dans la boucle de décision, aucune donnée du simulateur.

## 1. Ce qui a été mesuré avant de changer quoi que ce soit

Les stratégies de référence (`full_match` pierre par pierre, `stack_match` pile entière) ont été rejouées avec
les balises, les PAMI et la station, sur 8 scénarios (voir § 6). Les pertes de points se rangent en quatre familles :

| Perte observée | Où | Cause |
|---|---|---|
| 5 points PAMI au lieu de 10 | `ref_stack` réseau saturé, `ref_full` | la station **refuse** un couloir parce que *notre propre robot* travaille dessus à 80–85 s (il termine encore la 4ᵉ paroi) ; le PAMI reste à la maison |
| Retour manqué (−10 pts) | `ref_stack` avec adversaire bloqueur, patinage | aucun garde-fou de temps : le retour part trop tard ou reste bloqué sans jamais sortir de la situation |
| Un alignement de 18 s perdu | patinage | on attend le délai de la machine à états au lieu d'abandonner |
| 0 à 5 points PAMI | `ref_full` | non analysé en détail |

`ref_stack` fait déjà 4 parois sur adversaire inactif : il y a peu à gagner en nominal, le gain est dans la
**robustesse**. Les simulations n'ont pas été modifiées pour gonfler le résultat (seule une injection de panne
de préhension, désactivée par défaut, a été ajoutée à `gripper.gd` / `arena.gd`).

## 2. Architecture

```
                       autonomy/coordination/
  corridors.py   couloirs des PAMI (polylignes de pami/paths.py, repère équipe), rayon libre, exposition
  durations.py   durées mesurées (measured_durations.json) + correction en ligne (échelle bornée 0,8–2,0)
  director.py    directeur d'objectifs : DFS sur les séquences, valeur attendue, contrainte d'arrivée
  intent.py      message d'intention robot → station (29 octets UDP, HMAC)
  strategy.py    CoordinationMixin : branche tout cela sur StackMatchStrategy / FullMatchStrategy
  calibrate.py   ajuste la table de durées à partir des journaux (hors ligne)
                       team_station/intent.py   source d'observations « mon robot » + report des obstacles propres
```

La machine à états (INIT, DEPARTURE, TARGET_SELECTION, APPROACH, ALIGNMENT, GRASP, LIFT, TRANSPORT, RELEASE, RETURN,
SAFE_STOP) **ne change pas**. Le mixin remplace seulement trois décisions : *quel objectif*, *est-ce qu'on a
encore le temps*, *quand rentrer*. Chaque fonction de coordination peut être coupée par un drapeau :

```json
"coordination": {"time_management": true, "pami_coordination": true, "dynamic_objectives": true}
```

`mc_abl_time.json` (gestion du temps seule) et `mc_abl_time_pami.json` (+ coordination PAMI) servent aux
ablations. Une clé inconnue est refusée au chargement.

### 2.1 Directeur d'objectifs (`director.py`)

Un **objectif** est un cycle complet (pile → mur) avec ses jambes (`stack`, ou `stone_first` + 2 × `stone_follow`),
ses points (`pierres + 5` pour un mur de 3), les couloirs PAMI qu'il traverse (« exposition ») et les objectifs
qu'il rend inutilisables (`blocks` : un mur diagonal construit ferme l'accès à la pierre voisine).

À chaque fin de cycle, le directeur énumère les séquences d'au plus 4 objectifs et maximise

```
Σ p(succès) × points  +  points PAMI espérés  +  10 si arrivée avant 97 s
```

- `p(succès)` : 0,85 de base, ×0,5 par échec précédent de cet objectif, ×0,40 si un adversaire (balises + LiDAR
  confirmé) est à moins de 0,60 m du site, ×0,05 s'il est *sur* le site (0,35 m). Un site observé vide est retiré.
- **Contrainte dure** : la séquence doit permettre de **rentrer** (durée de sortie + retour mesurés) avant 97 s.
- **Terme souple par couloir** : 5 pts × 0,9 si le robot l'a quitté avant 84 s, ×0,8 jusqu'à 88,5 s, 0 après.
  C'est une **valeur**, pas un veto : sur `ref_stack` réseau saturé, finir la 4ᵉ paroi à 86,7 s rapporte
  47 points contre 44 si on l'abandonne, même en perdant un PAMI sur deux.
- À valeur égale, on garde l'ordre du plan (parois voisines à la suite) : mesuré 3 s plus rapide sur le premier
  déplacement.
- Chaque décision est journalisée (`director` : séquence retenue, 5 meilleures alternatives, adversaires vus, échelle de
  durée), donc relisible après coup.

### 2.2 Gestion du temps (`durations.py`, `strategy.py`)

- Durées **mesurées** sur les journaux de match (`measured_durations.json`, régénérable avec
  `python -m autonomy.coordination.calibrate`), pas des constantes saisies à la main.
- Correction en ligne : le rapport durée mesurée / durée prévue de chaque cycle ajuste une échelle (taux 0,5, bornée
  0,8–2,0). Sur patinage, le directeur raccourcit donc ses plans tout seul.
- L'heure de retour est **dynamique** : `return_time_s` = 97 s − durée de retour estimée depuis la position
  courante − marge de 2 s.
- **Abandon propre** : un chien de garde avant saisie arrête un cycle dont l'arrivée prévue dépasse l'échéance, au
  lieu d'attendre le délai de la machine à états.
- **Garde anti-blocage** : robot commandé qui ne bouge plus (mors accrochés) → petit recul, puis nouvel essai ; après
  2 essais le cycle est déclaré échoué (`obstacle`) et le directeur en choisit un autre.

### 2.3 Coordination avec les PAMI (`corridors.py`, `intent.py`, `team_station/`)

Les couloirs sont les polylignes de `pami/paths.py` (x = ±0,765 de y = 1,42 vers −0,22…−0,40, puis la douve). Le
robot :

1. ne construit pas et ne s'arrête pas dans un couloir pour travailler quand une autre option équivalente existe
   (terme souple ci-dessus) ;
2. dégage les couloirs avant 84 s (1 s de marge sur le départ autorisé à 85 s) ;
3. annonce son intention à la station.

**Message d'intention** (29 octets, UDP, `FORMAT = "<BBBBHhhhBBHBBBH"`) : version, phase, objectif courant, nombre
d'objectifs restants, pose estimée (**propre estimation, jamais la vérité simulateur**), heure prévue de dégagement
de chaque couloir, HMAC-SHA256 tronqué à 8 octets. Dernier message gagnant, périmé s'il a plus de 1,5 s. Clé et
port sont donnés par le superviseur (`"intent": true`).

**Côté station**, un message d'intention authentique et frais qui annonce « je dégage avant 89 s » fait **reporter**
le robot propre (`deferred_own`) : un PAMI qui trouve le robot sur sa route s'arrête à 0,40 m et repart quand
la voie est libre (comportement vérifié dans `pami/controller.py`), donc le chemin n'est plus refusé. Les
adversaires ne sont **jamais** reportés. **Un chemin n'est jamais déclaré libre faute d'observation** : sans
message (réseau coupé, message périmé, heure de dégagement tardive), le comportement de la station est exactement
celui d'avant.

Si le réseau tombe, les PAMI gardent leur plan embarqué (`far/opp_far`, `near/opp_near`) : scénario
`net_interrupted`.

### 2.4 Capteurs

| Besoin | Source | Où |
|---|---|---|
| Localisation globale, suivi de l'adversaire | observations des balises fusionnées (`fusion.opponents`) | `Context.opponents` |
| Approche et alignement | caméra embarquée | inchangé |
| Évitement local | LiDAR, indépendant des balises | inchangé (`supervise` appelle toujours le LiDAR en dernier) |
| Navigation, dérive | odométrie + IMU | garde anti-blocage |

Pas de vérité terrain : `tests/python/test_autonomy_ground_truth_audit.py` audite désormais aussi
`autonomy/coordination/`. Les deux robots exécutent le même code, chacun dans son repère d'équipe. Le canal d'intention
est signé avec une clé **par équipe** : l'autre équipe ne peut ni lire ni forger les messages.

## 3. États et décisions : ce que l'équipe peut modifier

| Je veux… | Je modifie |
|---|---|
| changer les points ou le plan | le bloc `plan` de la config (`StackPlanConfig`) ; les objectifs en sont dérivés |
| changer les marges de temps | `CoordinationConfig` : `abort_slack_s`, `return_margin_s` |
| changer l'attitude face à l'adversaire | `DirectorConfig` : `opponent_radius_m`, `p_opponent`, `occupied_radius_m` |
| changer le prix d'un couloir tardif | `DirectorConfig` : `pami_points`, `p_pami`, `late_factor`; `CorridorConfig` : `clear_by_s` |
| recalibrer les durées | `python -m autonomy.coordination.calibrate <runs…> --kind stack --out …` |
| couper une fonction | les trois drapeaux de `coordination` |

## 4. Comportement dégradé sans perception

- Sans balise (`beacon_loss`) le directeur n'a plus d'adversaire : il suit son plan nominal, le LiDAR protège
  localement.
- Sans réseau (`net_interrupted`), pas d'intention : la station ne reporte rien, les PAMI partent sur leur plan
  embarqué. Le robot garde sa gestion du temps (elle n'utilise que ses propres capteurs).
- Sans estimation fiable (`confidence == "lost"`) : maintien puis `SAFE_STOP`, comme avant.

## 5. Rejouer

```bash
.venv/bin/python -m examples.match_coordination.matrix \
    --strategies ref_stack,coord_stack --scenarios idle,blocker,slip --seeds 11,12,13 --out runs/mc
.venv/bin/python -m examples.match_coordination.matrix --report runs/mc/report.md --out runs/mc
```

Un match fait ~106 s de temps réel (balises en fenêtre) ; les matchs doivent tourner **l'un après l'autre**
(ports fixes, et deux Godot en parallèle faussent la boucle de contrôle).

## 6. Scénarios

`idle` (adversaire passif), `mirror` (même programme côté bleu), `blocker` (adversaire scripté qui se gare près
d'un site de travail), `net_saturated`, `net_interrupted` (lien balises jaune coupé 40–100 s, radio PAMI 60–100 s, lien
d'intention coupé), `slip` (adhérence ×0,5 pour y ∈ [0, 1]), `manip_fail` (1ʳᵉ saisie jaune en échec),
`beacon_loss` (nœuds jaunes coupés 20–48 s et 62–80 s). La graine fixe la physique, les PAMI et le réseau ; les
comparaisons sont **appariées** (même graine, même scénario).

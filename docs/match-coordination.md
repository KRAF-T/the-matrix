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
- Correction en ligne : l'échelle est la **médiane des 3 derniers** rapports durée mesurée / durée prévue (bornés
  0,8–2,0). Une moyenne exponentielle, essayée d'abord, montait à 1,3–1,45 après un seul cycle lent et faisait
  abandonner le 4e mur que la référence réussit ; la médiane ignore un cycle isolé mais suit un patinage durable.
  Le cycle de pile mesuré en ligne est ≈ 18,9 s + 1,06 s/m (148 cycles, écart-type résiduel 2,6 s).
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

**Côté station**, un message d'intention authentique, frais **et fiable** qui annonce « je dégage avant 89 s » fait
**reporter** le robot propre (`deferred_own`) : un PAMI qui trouve le robot sur sa route s'arrête à 0,40 m et repart quand
la voie est libre (comportement vérifié dans `pami/controller.py`), donc le chemin n'est plus refusé. Les
adversaires ne sont **jamais** reportés.

*Fraîcheur.* L'âge d'un message est `heure du match − horodatage d'émission` (`t_s`, horloge du match du robot, la même
que celle de la station), pas l'heure d'arrivée du datagramme : un message retardé, mis en tampon ou rejoué est vieux
quand il arrive, et un message daté du futur (> 0,5 s) est refusé.

*Fiabilité.* Une promesse de dégagement n'est **pas** crue si le robot annonce qu'il est retenu par un obstacle
(`hold`), coincé (`stuck`, bit 8 des drapeaux : mouvement commandé sans effet, ou coincement dans les 8 dernières
secondes), en phase `OBSTACLE_WAIT`, `SENSOR_WAIT`, `LOCALIZATION_RECOVERY`, `ABORT` ou `INIT`, ou si son incertitude de
position `sigma_xy` dépasse 0,10 m : dans tous ces cas il ne peut pas dire quand il sera parti, et le chemin reste
refusé comme avant. La station écrit dans son journal (`intent.promise_reliable`, `intent.promise`) pourquoi. **Un chemin n'est jamais déclaré libre faute d'observation** : sans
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

### 2.5 Évitement directionnel et orientation (`lidar.py`, `strategy.py`)

Le gel LiDAR du programme de référence teste chaque piste confirmée contre une **boîte alignée sur le repère robot**
(l'empreinte plus la distance d'arrêt le long du mouvement) élargie du rayon de la piste *en carré*. Deux défauts en
ont été mesurés dans la boucle de retour face à un adversaire garé à ~0,75 m (match `blocker`, graine 11) :

1. dans les coins de la boîte élargie, une piste en diagonale que l'empreinte ne touche pas déclenchait quand même
   un gel (`closing = lx·vx + ly·vy > 0` suffisait) ;
2. l'anticipation utilisait la vitesse *commandée* (jusqu'à 0,66 m/s avant saturation du pont) alors que le robot ne
   dépasse pas 0,35 m/s.

Le retour se terminait donc en `held 8.0 s … → SAFE_STOP` hors de la zone de départ (0/3 avant ce travail, comme dans
la référence). Avec `lidar.swept_zone: true` (programmes coordonnés) la zone est l'**empreinte balayée le long du
mouvement** sur la distance d'arrêt (enveloppe convexe), une piste bloque si elle est à moins de son rayon de cette
zone (coins arrondis), et l'anticipation est bornée à la vitesse que le pont peut livrer. Tout obstacle devant le
robot bloque exactement comme avant (tests `LidarDirectionalTest`), la règle « on peut toujours reculer »
(vitesse de rapprochement négative) et le balayage en rotation sont inchangés ; la protection n'est ni désactivée ni
assouplie devant. Désactivé par défaut : la référence reste identique.

*Orientation.* Le cap d'arrivée (−π/2, mâchoires vers la table) est conservé : la zone de départ est à y = 1,32 et le
bord de la table à 1,5, retourner les mâchoires vers le bord (cap +π/2) les ferait dépasser (0,29 m) ; faire pivoter le
robot en route (non essayé) ajouterait un balayage de rotation de 0,42 m de rayon, plus conservateur que la translation.
Le cap n'est donc pas modifié : c'est le test de zone qui l'a été.

### 2.6 Récupération sur sol glissant (`control.py`)

Sous adhérence ×0,5 les commandes proches du minimum (0,008 m/s, 0,03 rad/s des limites `slow`) ne font pas décoller le
robot : l'alignement final « rampe » sans converger (mesuré : x stable à 0,669 m pendant 6 s avec des commandes de
0,01 m/s), le délai d'alignement de 18 s expire, et le cycle est perdu. `MotionLimits` gagne, **désactivés par défaut** :

- `breakaway_boost_max` : si l'erreur n'a pas diminué depuis `stall_s` (0,8 s), le minimum de vitesse/rotation est
  multiplié par 1,5 (jusqu'à ×4), puis relâché dès que le robot avance (÷1,25 par fenêtre) ;
- `relax_after_s` / `relax_factor` : un but qui reste à moins de 4 × la tolérance pendant 2 s sans l'atteindre est
  accepté (le résiduel est sous ce que la saisie exige : 1,6 cm de cap sur 0,4 m = 6 mm).

Les stratégies coordonnées les activent (`coordination.slip_recovery`). Compteurs : `PoseController.stall_events`,
`relaxed_goals`.

### 2.7 Points PAMI : seulement pour une équipe qui en aligne

Le superviseur pose `MATRIX_PAMI_TEAM=1` pour le robot de l'équipe dotée de PAMI, `0` pour l'autre (ou la clé
`coordination.pami_team` la fixe). Sans information, **aucun PAMI n'est supposé**. Pour une équipe sans PAMI : le
directeur a `pami_points = 0` (aucun terme de couloir, aucun coût de sortie tardive), aucun objectif n'est « exposé »,
aucun message d'intention n'est publié. Dans `mirror`, le robot bleu ne compte donc plus de points PAMI.

### 2.8 Vérification d'arrivée (`strategy.py`, `verify_arrival`)

Sous patinage les roues sur-mesurent la fin du retour : estimation à y = 1,36 m pour une position réelle de 1,17 m
(relevé avec la trace d'évaluation, seed 21), puis un recalage LiDAR ramène l'estimation à la vérité une seconde plus
tard — le robot s'était déjà arrêté 16 cm trop court (arrivée 5 au lieu de 10). Le premier « arrivé » n'arrête donc plus
le robot : il attend 1,2 s, revérifie que l'empreinte estimée est dans la zone et à moins de 3 cm de la pose d'arrivée,
et se ré-approche sinon (3 fois au plus, jamais à moins de 4 s de l'arrêt final). Désactivable (`verify_arrival=false`).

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
`beacon_loss` (nœuds jaunes coupés 20–48 s et 62–80 s). La graine fixe le bruit de la physique,
des PAMI et du réseau, **pas le déroulement du match** (voir ci-dessous) ; les comparaisons sont **appariées** (même
graine, même scénario, exécutées l'une après l'autre) et reposent sur ≥ 10 graines.

### Pourquoi deux matchs de même graine diffèrent

Mesuré avec `python -m examples.match_coordination.divergence DIR_A DIR_B` sur deux `coord_stack/idle/s11` : mêmes
décisions et même score (52), mais **3043 contre 3141 itérations de la boucle de contrôle**, latence de pont p95 ≈ 60 ms,
et un écart de trajectoire dès 6 s (13 mm), puis jusqu'à 1,3 m une fois les cycles décalés (retards de 4 s aux
transitions). Cause : le simulateur tourne **en temps réel** à côté des processus de contrôle (2 robots, balises,
station, PAMI), sans pas synchronisé ; l'ordonnancement fait varier la cadence et la latence de chaque commande, la
boucle fermée (convergence d'alignement, instant de saisie) amplifie. Ce n'est ni une graine oubliée ni un `random`
non initialisé (`random_seed` du simulateur, des PAMI et du réseau sont fixés). On ne réduit pas cette variance en
modifiant la physique ; on la traite par la statistique (paires, ≥ 10 graines, intervalle de confiance) et on garde
les indicateurs de timing (`timing.loop_hz`, `bridge_ms_p95`) dans chaque `summary.json`.

# Match complet — stratégie du côté jaune (robot principal)

Cible : un match de 100 s joué par le robot jaune, le robot bleu restant inerte (`--dual-idle`, ou `"mode": "idle"` du superviseur).
Tout est écrit dans le repère d'équipe (jaune = monde, y > 0) ; le même plan se joue côté bleu par la rotation de π.

## 1. Ce que le simulateur permet de jouer

| Action du règlement | Points | Dans le simulateur ? | Décision |
|---|---|---|---|
| Pierre posée dans une zone de construction | 1 / pierre | oui | **oui** |
| Mur (3 pierres à plat empilées, zone 200×400) | 5 | oui | **oui, objectif principal** |
| Tour (1 pierre debout) | 5 | pince : prise à plat uniquement | non (pas de moyen de la dresser) |
| Porte (2 debout + 1 à plat) | 20 | idem | non |
| Retour du roi (robot dans la salle du trône) | 5 / 10 | oui | **oui, 10 pts garantis** |
| Graal (montée sur pierre / robot) | 5 + 5/niveau | non modélisé | hors simulateur |
| PAMI (douves, attaque PAMI) | 5 + 5 | non modélisé | hors simulateur (déclenchement à 85 s) |
| Boulets (château adverse) | 5 + 15 | non modélisé | hors simulateur |

Le plan simulé vise donc : **mur 3 pierres (8 pts) + retour complet (10 pts) = 18 pts**, avec un deuxième mur symétrique en bonus si le temps le permet (jusqu'à 26 pts). Le score réel n'est pas calculé par le simulateur : `autonomy/scoring.py` le recalcule hors ligne à partir de la vérité terrain.

## 2. Choix de géométrie

Le point clé : **la carrière et la zone de dépose doivent être voisines**, car 3 pierres = 3 allers-retours.

* Carrière `q_-0.465_back` : pile de 3 pierres en (0,92 ; 0,465), axe long selon y. Prise par le côté intérieur, robot en (0,67 ; 0,465) face à +x.
* Zone `wall_diag_back` : mur diagonal centré en (0,429 ; 0,821), axe π/4. Dépose robot en (0,606 ; 0,644), cap 3π/4. Distance prise → dépose : **0,19 m** (au lieu de 0,82 m vers le mur central dans la version de référence).
* Symétrique : `q_-0.465_front` (−0,92 ; 0,465) → `wall_diag_front`, prise en (−0,67 ; 0,465) cap π, dépose en (−0,606 ; 0,644) cap π/4.
* Les carrières centrales (±0,5 ; 0) sont **évitées** : elles sont sur la ligne médiane, donc à portée de l'adversaire.
* Les carrières (±0,92 ; 1,08) sont collées au mur `wall_back/front` : un mur construit y gênerait la prise (châssis en conflit), on ne les utilise pas.

Empilage : les pierres se prennent aux niveaux 3, 2, 1 (haut vers bas) et se posent aux niveaux 1, 2, 3 (`level1/2/3` de la pince, centre à 55/165/275 mm).

## 3. Liste d'actions et budget temps

Budget calé sur le run de référence (une pierre en 43 s : départ 10 s, alignement 15 s, transport 8 s) et sur les gains visés (§4).

| # | Action | Durée visée | Cumul | Condition de passage |
|---|---|---|---|---|
| 0 | Init : capteurs frais, biais gyro, pince ouverte | 0,5 s | 0,5 | encodeurs + IMU reçus |
| 1 | Sortie de la salle du trône : recul de 0,14 m puis trajet planifié vers le point d'observation (0,37 ; 0,465 ; cap 0) | 5 s | 6 | arrivé à ±5 cm |
| 2 | Observation de la pile (caméra embarquée, tag 13), niveau du haut | 1,5 s | 7,5 | ≥ 3 détections, écart < 3 cm |
| 3 | Approche à 0,40 m, alignement (latéral ≤ 8 mm, cap ≤ 1,5°) | 4 s | 11,5 | sinon correction (≤ 5 itérations) |
| 4 | Approche aveugle finale (0,15 m, lente) + fermeture + levage | 4 s | 15,5 | « pierre saisie » + `holding` |
| 5 | Recul, trajet 0,19 m + rotation 135°, dépose niveau 1 | 4 s | 19,5 | pose atteinte ±6 mm |
| 6 | Ouverture, recul de 0,18 m | 2 s | 21,5 | pince ouverte |
| 7 | Pierre 2 : retour, observation, alignement, prise (niveau 2), dépose niveau 2 | 17 s | 38,5 | idem 2–6 |
| 8 | Pierre 3 : idem (niveau 1 → dépose niveau 3) | 17 s | 55,5 | idem |
| 9 | Bonus : cycle B (miroir) tant que `temps + durée estimée + retour ≤ 96 s` | 0–35 s | ≤ 90 | garde de temps |
| 10 | Retour salle du trône par trajet évitant le mur construit, cap −π/2, y = 1,32 | 6 s | ≤ 96 | robot entièrement dans la zone |
| 11 | Arrêt (`SAFE_STOP`) | — | 98 | garde de fin de match |

Actions hors simulateur, à répartir par la même ligne de temps sur le vrai robot : Graal déposé en salle du trône avant le match, boulets chargés ; PAMI lâchés **à t ≥ 85 s** (sortie avant = retrait) ; boulets du robot tirés pendant la phase d'attaque (85–100 s) si le robot est arrêté en zone d'arrivée.

## 4. Où se gagne le temps par rapport à la référence

| Poste | Référence | Plan | Moyen |
|---|---|---|---|
| Départ | 10 s | ≈ 5 s | un seul trajet planifié, translation + rotation simultanées, pas de seconde phase « precise » |
| Alignement | 15 s (6 itérations à 1,5 mm) | ≈ 4 s | tolérance latérale 8 mm ; l'écart mesuré est corrigé dans l'approche finale (centre de la pierre ramené sur l'axe de la pince) |
| Transport | 8 s | ≈ 3,5 s | zone voisine, rotation à 1,2 rad/s, vitesse de transport 0,25 m/s |
| Retour | 3 s | ≈ 6 s | plus long car on contourne le mur construit |

## 5. Évitement

Trois familles d'obstacles, traitées différemment parce que le LiDAR (plan à 0,39 m) **ne voit ni les pierres ni les murs** (hauteur ≤ 0,33 m).

1. **Statiques connus (carte)** : bordures, 10 piles de carrières, pierres déjà posées par nous. Un planificateur sur grille de 2 cm (A*, rayon robot 0,22 m, lissage par visibilité) calcule les trajets de sortie, de transit et de retour. Chaque pierre posée est ajoutée à la carte au moment du `release`. Le dernier mètre vers une pile (approche, prise) reste un mouvement direct, la pile étant la cible.
2. **Dynamiques (adversaire)** : pistes LiDAR confirmées sur 2 scans. Trois niveaux de réponse :
   * arrêt immédiat si une piste entre dans la zone d'arrêt (empreinte + marge + v·réaction + v²/2a) — déjà fourni par le superviseur ;
   * **replanification** autour de la piste (disque de rayon piste + 0,15 m) dès qu'elle coupe le trajet restant, au plus toutes les 0,4 s ;
   * si le blocage dure plus de 8 s : abandon de la tâche, retour en salle du trône.
3. **Défaillances** : si une prise échoue deux fois ou si la pile n'est plus lisible, le cycle courant est abandonné (pince ouverte) et on passe au cycle suivant, au plus deux fois ; sinon retour. Perte de l'odométrie ou de la localisation → arrêt maintenu puis `SAFE_STOP`.

Règles de priorité fixes : (1) être entièrement dans la salle du trône à la fin (10 pts valent plus qu'une pierre) ; (2) ne jamais commencer une pierre si elle ne peut pas être déposée avant 90 s ; (3) ne jamais traverser la ligne médiane (zone adverse) ; (4) une pierre tenue à 90 s est déposée en zone si le robot y est, sinon posée sur place avant le retour.

## 6. Résultats mesurés (adversaire inactif, côté jaune)

Lancement : `python -m autonomy.run --config autonomy/configs/full_match.json --out runs/X --launch-godot --no-record --godot-arg=--dual-idle`
(ajouter `--godot-arg=--dashboard` pour le tableau de bord ; `python -m autonomy.scoring runs/X` donne le score
officiel recalculé depuis la vérité terrain, `python -m autonomy.timeline runs/X` la chronologie des décisions).

| Référence | Score | Détail |
|---|---|---|
| Stratégie de base (1 pierre, `stage_b`, adversaire mobile) | 11 | 1 pierre + 10 arrivée, 43 s |
| Match complet, run 22 | **18** | 3 pierres en mur (+5), arrivée 10, dernière pierre posée à 76 s, arrivée à 90 s |
| Match complet avec dashboard (`runs/full_dashboard`) | **18** | idem, dernière pierre à 78 s, arrivée à 90 s |

Chronologie du run 22 : départ 1,3 s, 1ʳᵉ saisie 15 s, dépôts à ≈ 26 s / 52 s / 76 s (≈ 25 s par pierre), retour 78 → 90 s.
Le budget de 55 s pour 3 pierres du §3 était optimiste : le cycle mesuré est de 25 s (alignement 6-7 s, transport 6-7 s,
dépôt 3 s, approche 6 s). Le second mur (quarry avant) ne rentre donc pas dans les 100 s ; la garde de temps le refuse.

Défauts trouvés et corrigés pendant la mise au point :

- **Simulateur** : `arena.gd` (la pierre tenue bloquait toute rotation du robot) et `gripper.gd` (la pierre tenue bloquait
  l'ouverture/levage des mors) construisaient `query.exclude` sur une copie ; corrigé avec un tableau typé.
- **Alignement** : distance d'alignement ramenée à la valeur d'origine (0,40 m) : plus près, l'étiquette de la pierre du
  haut sort du champ et le robot saisit deux pierres empilées d'un coup. Tolérance latérale 2,5 mm (la pince tolère ≈ 3 mm).
  Si les mors se bloquent à la fermeture : réouverture et décalage de ±3 mm sans repasser par un nouvel alignement.
- **Rotation avec les mors levés** : ils balaient 0,34 m autour du robot. Le robot tourne donc en un point choisi
  (recul de 0,40 m du quarry avec la pierre ; point (±0,55 ; 0,34) à l'approche suivante) et la pince ne descend au niveau
  de la pile qu'après la rotation.
- **Dépôt** : attendre 1,3 s l'ouverture des mors avant de bouger ; après la dernière pierre, reculer de 0,30 m puis se
  tourner pour que les mors ne pointent plus vers le mur, sinon la pierre du haut est renversée au départ.
- **Levée de pince en échec** : ouverture, recul et nouvelle tentative au lieu de passer en retour.

Limites connues : le run n'est pas déterministe d'un lancement à l'autre (une saisie ratée coûte ≈ 10 s et fait perdre la
troisième pierre ; le run 21 donnait 11 pour une pierre renversée). L'évitement dynamique (suivi lidar, replanification,
attente) est implémenté mais **non exercé** : l'autre robot est inactif. Graal, PAMI, boulets, tour et porte ne sont pas
simulés ou pas réalisables avec la pince actuelle.

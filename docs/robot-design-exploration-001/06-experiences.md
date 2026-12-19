# 6. Expériences priorisées : simulation et prototype

## 6.0 Règles communes

- **Le modèle de référence ne change pas.** Toute variante est un fichier de configuration ou un mode explicite, et le profil `nominal` reste la base. Une extension du simulateur doit s'accompagner d'un test de non-régression qui reproduit S1 à l'identique.
- **Mêmes conditions pour toutes les variantes** : même profil, mêmes graines (1 à 20), deux couleurs, même version du code (hash noté dans `run_config.json`). Une stratégie adaptée à une architecture est un *couple* stratégie + matériel ; on le compare au couple de référence et on l'indique explicitement.
- **Score qualifié** : toujours rapporter « score partiel hors ligne (pierres, murs, arrivée) ». Graal, PAMI, boulets, tours et portes ne sont pas comptés, pas plus que les éléments contrôlés à la fin ou les pierres posées sur une pierre valide.
- **Métriques systématiques** : score partiel ; durée de chaque état et de chaque sous-étape ; taux de réussite des prises (première tentative et total) ; nombre et heure des contacts robot ↔ pierre ou construction ; arrêts d'évitement (nombre, durée totale) ; distance minimale à l'adversaire ; distance parcourue ; heure d'entrée en zone et arrivée complète ou partielle ; périmètre et hauteur maximaux.
- **Effectifs** : 20 graines × 2 couleurs = 40 matchs-robot par condition, soit environ 35 min pour 20 matchs doubles à ≈ 100 s. Une différence de taux de réussite de 10 points n'est pas détectable sous ≈ 40 essais : ne pas conclure sur 5.

## 6.1 Extensions du simulateur nécessaires avant de conclure

| Id | Extension | Nécessaire pour | Effort |
|---|---|---|---|
| X0 | Script de série (`--seeds`, tableau agrégé), **compteur de contacts** horodaté, score en fonction du temps | tout | faible |
| X1 | Tolérances de prise paramétrables (latérale, profondeur, hauteur, angle) dans `gripper_config`, avec les valeurs actuelles par défaut | B / S2 | faible |
| X2 | Levée d'une pierre portant d'autres pierres libres (charge posée), avec limite de levée configurable ; frottement carton/carton paramétrable | C-b, D0 / S3 | moyen |
| X3 | Géométrie V3 : base de 285 mm, mors rentrés au départ, calcul du périmètre et de la hauteur instantanés | conformité, toutes variantes | moyen |
| X4 | Capteurs de distance directionnels et multizone (réutiliser `lidar.gd` `trace()` avec montage, cône et cadence) ; proxies du **corps** adverse | B, E capteurs | moyen |
| X5 | Obstacles bas : PAMI (cylindres de Ø 80–120 × 150 mm, mobiles après 85 s) ; pierre déplacée posée au sol | F2, A′ | faible à moyen |
| X6 | Adversaires scriptés variés : traversée de notre moitié, attente devant la salle du trône, poussée d'une construction | 6.2 niveau 4 | moyen |
| X7 | Pierre debout et zones de tour au score | E / S4 | élevé : seulement après S3 |

## 6.2 Protocole en simulation, par niveaux

### Niveau 1 — Base de référence

| Id | Hypothèse | Paramètres | Essais | Critère |
|---|---|---|---|---|
| **S-1** | Le code de `363d159` redonne la distribution de S1 (série m1–m5, déjà jouée avec ce réglage) sur 40 essais, et l'état de `arena.gd` est fixé et enregistré | `full_match.json`, profils `nominal` puis `stress` | 40 + 40 | Établit la référence (moyenne, quartiles, P(18), causes). Pas de seuil : c'est la référence |
| S-1b | Mesurer la fréquence de destruction de nos constructions (1 cas sur 10 dans la série, avec un recul de 0,20 m) et en identifier la manœuvre fautive | idem, avec contacts (X0) | même série | fréquence et manœuvre identifiées ; correctif évalué ensuite sur 40 essais (0 contact visé) |

### Niveau 2 — Variations isolées (une seule à la fois)

| Id | Hypothèse | Paramètre modifié et valeurs | Justification des valeurs | Critère pour poursuivre |
|---|---|---|---|---|
| S-2a | La tolérance de capture domine le temps d'alignement | X1 latérale : 3 / 6 / 10 / 15 mm ; tolérance d'alignement de la stratégie adaptée à 0,8 × la capture | bornes d'un patin chanfreiné à mesurer en P1 | alignement ≤ 4 s par pierre et prises réussies au 1ᵉʳ essai ≥ 90 % à 10 mm → B vaut le prototype |
| S-2b | L'attente fixe de 1,3 s à la dépose est inutile | 1,3 / 0,5 / 0,2 s | temps d'ouverture réel inconnu (P1) | aucune hausse des contacts |
| S-2c | La vitesse et l'accélération ne sont pas le goulot | vitesse max. 0,30 / 0,40 / 0,50 m/s ; accél. : profils nominal et stress | plage plausible de motorisation | si le gain est < 3 s par match, ne pas investir dans la motorisation |
| S-2d | La vitesse de levage compte peu | 0,05 / 0,10 / 0,20 m/s | étude V3 : 225 mm en 3,4 s, idéal à vide | idem |
| S-2e | La garde de temps du retour explique les arrivées partielles | marge de retour 0 / 5 / 10 s (S5) | retour mesuré de 8 à 17 s | P(arrivée complète) ≥ 95 % sans perte de pierres moyenne > 0,5 |
| S-2f | La position du LiDAR suffit pour le mât à 360° | hauteur 0,37 / 0,39 / 0,41 m ; secteurs aveugles du mât ; profil `nominal`/`stress` | tangage de montage LD06 de 0,5–2° (fiche) | détection du mât adverse ≥ 99 % des tours jusqu'à 2 m |

### Niveau 3 — Variantes combinées prometteuses

| Id | Variante | Prérequis | Critère |
|---|---|---|---|
| **S-3a** | S2 = meilleure combinaison du niveau 2 + garde S5 | X1 | moyenne ≥ 17,5 et P(18) ≥ 85 % (à comparer à S-1) |
| **S-3b** | S3 = D0, pile tenue par la pierre du bas, accél. ≤ 1 m/s², levée de 8 mm | X2 ; réponse I-6 | ≥ 2 murs dans ≥ 70 % des essais ; pile renversée ≤ 10 % des transports ; frottement balayé de 0,3 à 0,6 → la conclusion ne doit pas dépendre d'un seul μ |
| S-3c | S3 + S2 (patins de centrage pour la pierre du bas) | X1, X2 | gain d'au moins 1 mur sur S-3b, sinon abandonner la combinaison |

### Niveau 4 — Adversaire actif et obstacles bas

| Id | Scénario | Prérequis | Métriques et critère |
|---|---|---|---|
| S-4a | Adversaire en miroir (mode deux robots existant) | — | référence d'interaction |
| S-4b | Adversaire qui traverse vers notre carrière, ou qui attend devant notre salle du trône à 80–100 s | X6 | 0 collision ; temps d'arrêt ; **la politique « blocage > 8 s → abandon » doit coûter moins de 8 points en moyenne** |
| S-4c | PAMI adverses vers nos douves à partir de 85 s ; architectures A, A′, E | X4, X5 | 0 contact robot ↔ PAMI ; pour A′, l'arrêt avant 85 s est réalisé dans ≥ 99 % des essais |

### Niveau 5 — Défaillances

| Id | Injection | Paramètre | Critère |
|---|---|---|---|
| S-5a | LiDAR absent ou figé | `lidar_enabled=false` à t = 30 s ; latence de 0,5 s | arrêt sûr en < 0,5 s, puis retour ou attente |
| S-5b | Mesure retardée | latence LiDAR 0,05 / 0,2 / 0,5 s (`overrides`) | distance minimale à l'adversaire > 0 ; dégradation progressive |
| S-5c | Prise ratée forcée | tolérance de capture à 0 sur la 2ᵉ pierre | le robot passe à la suite et reste ≥ 13 points |
| S-5d | Objet déplacé | carrière décalée de 3 et 6 cm, pile tournée de 5° (`stage_c_*` existants) | aucune prise à l'aveugle sur une position fausse |
| S-5e | Trajet bloqué | obstacle statique sur le trajet du retour | arrivée au moins partielle |
| S-5f | Capteur ToF bas masqué (pile portée) | secteur aveugle avant | vitesse réduite automatiquement |

**Limites du modèle qui peuvent fausser les résultats** : pas de masse ni de couple robot ; contacts simplifiés et poussée de 12 N supposée ; carton rigide sans frottement calibré ; LiDAR à boîtes sans divergence ; tolérances de prise idéalisées ; retour `holding` parfait ; adversaire scripté. **Un gain mesuré uniquement sur une dimension non modélisée (frottement, serrage, basculement) n'est pas une preuve.** Il doit être confirmé en P1 à P7.

## 6.3 Essais physiques courts sur prototype

Matériel : 10 pierres réelles RAJA BLFA01 (ou équivalent), un morceau de vinyle de tapis, la pince V3 ou une maquette, le LD06, 2 TF-Luna, 2 VL53L8CX, un chronomètre ou une vidéo à 60 images/s, un mètre ruban, un luxmètre.

| Id | Mesure | Protocole court | Réinjection dans le simulateur |
|---|---|---|---|
| **P1** | Temps réels de prise, levage, transfert et dépose ; tolérance de capture | 20 prises par niveau ; décalages latéraux de 0, 3, 6, 10 et 15 mm et angles de 0, 3 et 6° ; patins plats ou chanfreinés ; vidéo à 60 images/s | vitesses de `gripper.gd`, tolérances X1, attente de dépose |
| **P2** | Vitesse, accélération et distance d'arrêt | consigne échelon à 0,3 et 0,5 m/s, arrêt commandé ; à vide, avec 1 pierre, avec une pile ; 10 répétitions ; mesure au sol et à la vidéo | `dynamics_profiles.json` (accél., décél., retard moteur, glissements) ; tableau § 3.3 |
| **P3** | Stabilité d'une pile portée (D0) et d'une pierre posée (C-b) | pile tenue par la pierre du bas, levée de 5 à 10 mm ; rampes d'accélération de 0,5 à 3 m/s² ; rotations à 0,6 et 1,2 rad/s ; 10 essais par point ; noter glissement et basculement ; mesurer μ carton/carton (plan incliné) | frottement X2 ; limite d'accélération en charge |
| **P4** | Détection des pierres, bordures, robots et PAMI selon la position | maquette de PAMI (cylindre de Ø 80 × 150 mm, couleurs bleue, noire et blanche), mât de 70 mm noir et blanc, pierre, bordure grise ; distances de 0,1 à 2 m tous les 0,1 m ; angles de 0, 30 et 60° ; LD06, TF-Luna et VL53L8CX | probabilité de détection et bruit par capteur (`lidar_profiles.json` et nouveaux profils X4) |
| **P5** | Effet de l'éclairage et des matériaux | P4 répété sous 3 éclairages (pièce, projecteur de ≈ 1 000–2 000 lx mesuré, lumière rasante) ; carton mat, vinyle, ruban noir | idem, avec facteur d'éclairage |
| P6 | Faisabilité du redressement d'une pierre (E2) | maquette carton d'une butée ; 20 essais ; temps et taux de réussite | décide de l'extension X7 |
| P7 | Angles morts réels du robot | LD06 monté dans le mât réel ; rotation lente du robot devant une cible fixe ; relevé des secteurs masqués | `blind_sectors_rad` |

**Hypothèses qui resteront non validées après ces essais** : comportement face à un vrai robot adverse (vitesse, matériaux, évitement) ; tapis officiel et salle réelle (éclairage, jointures, captation) ; usure en série de 3 matchs ; arbitrage réel de la démonstration d'évitement ; dispersion entre lots de pierres (densité variable selon l'organisateur, jeu § G.2).

## 6.4 Ordre recommandé (≈ 2 à 3 semaines de travail)

1. X0 + S-1 (référence chiffrée) ; **en parallèle, envoyer les questions aux arbitres** (I-1, I-4, I-6) et réaliser P1, P2 et P3, qui ne demandent qu'une pince et des cartons.
2. X1 → S-2a, S-2b, S-2e → S-3a. Décision sur B.
3. Selon la réponse I-6 et P3 : X2 → S-3b. Décision sur D0, D1 ou D2.
4. P4 et P5 → X4, X5 → S-4c. Décision sur E ou A′ pour l'évitement.
5. S-4b, puis le niveau 5 sur l'architecture retenue.

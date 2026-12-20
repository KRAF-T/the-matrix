# 3. Matrice des architectures de perception et d'évitement

Les caractéristiques des capteurs sont **nominales**, issues des fiches constructeur archivées dans `../docs/datasheets/` (voir [07](07-sources.md)). Elles ont été obtenues sur cible blanche à 88–90 %, à 25 °C et sans lumière parasite. Les performances sur une pierre en carton, un mât noir, un PAMI de couleur ou sous les projecteurs d'une salle **ne sont pas connues** et doivent être mesurées (essais P4 et P5 de [06](06-experiences.md)).

## 3.1 Quatre fonctions distinctes

| Fonction | Besoin | Capteurs actuels |
|---|---|---|
| F1 — Évitement d'un robot adverse | Détection à 360° du mât (350–430 mm) et du corps ; latence courte | LiDAR à 390 mm (le mât seulement) |
| F2 — Objets bas : PAMI (150–175 mm, sans mât), pierres déplacées, bordures | Détection sous 150 mm, surtout dans le sens du mouvement | **aucun** |
| F3 — Localisation | Repères fixes, cap | codeurs, IMU, recalages LiDAR sur repères (188 recalages par match dans `m1`) |
| F4 — Alignement fin de prise | ±2,5 mm latéral et quelques degrés de cap aujourd'hui | caméra embarquée (ArUco 13) et carte |

Un même capteur n'a pas besoin de remplir les quatre fonctions. F1 et F2 relèvent de la sécurité et de l'homologation ; F3 et F4 relèvent du score.

## 3.2 Capteurs candidats (fiches constructeur)

| Capteur | Type | Portée nominale | Champ | Cadence | Notes de fiche |
|---|---|---|---|---|---|
| LDROBOT LD06 (actuel) | LiDAR 2D rotatif | 0,02–12 m (70 %) | 360°, ≈ 1° entre points | 10 Hz typ. (5–13), 4 500 points/s | précision de 30 mm typ. ; tangage de montage de 0,5° typ. (2° max) ; 30 klux. Copie de revendeur |
| LDROBOT STL-19P | LiDAR 2D rotatif | 0,03–12 m (80 %), 0,03–8 m (4 %) | 360°, 0,72° | 6–13 Hz, 5 000 points/s | ±10 mm sous 0,5 m ; 60 klux |
| Benewake TF-Luna | ToF directionnel | 0,2–8 m (90 %) ; **0,2–2,5 m (10 %)** | **2°** (spot de 3,5 cm à 1 m) | 1–250 Hz, 100 Hz par défaut | zone aveugle de 20 cm ; mesure fiable seulement si la cible couvre tout le spot ; mesure anormale sur un bord ou avec deux cibles ; 70 klux ; ≈ 27–36 € |
| Benewake TFmini-S | ToF directionnel | 0,1–12 m (90 %) ; 0,1–7 m (10 %) | 2° | jusqu'à 1 000 Hz | 5 V, 140 mA |
| ST VL53L5CX | ToF multizone 8 × 8 | 3,5 m (blanc, obscurité) ; **1,1 m (blanc) et 0,8 m (gris 17 %) sous 5 klx** | 45° × 45° | 15 Hz en 8 × 8 | ≈ 20 $ en carte Pololu |
| ST VL53L8CX | ToF multizone 8 × 8 | 4 m (obscurité) ; **1,55 m (blanc) et 1,15 m (gris) sous 5 klx** | 45° × 45° | 15 Hz en 8 × 8, 60 Hz en 4 × 4 (limite de 15 Hz en 8 × 8 non vérifiée dans UM3109) | meilleure tenue à la lumière que le L5CX ; ≈ 25 $ |
| ST VL53L1X | ToF à zone unique | 3,6 m (obscurité) ; ≈ 0,7 m en lumière forte | 15–27° | ≤ 50 Hz | — |

Ordres de grandeur utiles :
- Un PAMI fait au moins 80 mm de diamètre. Un faisceau TF-Luna de 2° ne le détecte que s'il est **dans l'axe** : couvrir les 0,30–0,37 m de largeur avant avec des faisceaux parallèles demande environ 5 capteurs par direction. Un VL53L*CX couvre 45° avec 64 zones de ≈ 5,6°.
- Un mât de 70 mm reçoit ≈ 5/*d* points LiDAR par tour (*d* en m). Le filtrage actuel demande 2 points confirmés sur 2 tours, ce qui borne la détection fiable à ≈ 2–2,5 m : c'est suffisant pour l'évitement.

## 3.3 Comportement d'arrêt : formule et paramètres

Distance parcourue par notre robot entre l'apparition d'un obstacle et l'arrêt :

`d_arrêt = v · T + v² / (2 a)`, avec `T = t_détection + t_confirmation + t_logiciel + t_moteur`.

La fermeture totale ajoute le déplacement de l'adversaire pendant ce temps (`v_adv · (T + v/a)`), mais **v_adv est inconnue** et dépend de son propre évitement.

| Paramètre | LiDAR 10 Hz actuel | ToF bas (TF-Luna à 100 Hz, VL53L8CX à 15 Hz) | Statut |
|---|---|---|---|
| t_détection | 0,1–0,2 s (attente du passage du faisceau, puis fin du tour) | 0,01 s / 0,07 s | calcul d'après les cadences de fiche |
| t_confirmation | +0,1 s (2 tours) | 2–3 trames : 0,02–0,03 s / 0,13–0,2 s | choix logiciel |
| t_logiciel | ≈ 0,05 s | ≈ 0,05 s | [hyp], à mesurer sur la cible embarquée |
| t_moteur | 0,025 s (sim. nominale) | idem | [hyp] |
| Somme T | **≈ 0,28–0,38 s** (la stratégie suppose 0,35 s) | ≈ 0,1 s / ≈ 0,3 s | — |

Distance d'arrêt propre `d_arrêt` (m) pour T = 0,35 s, **sur hypothèses de décélération** :

| v (m/s) | a = 0,8 m/s² (stratégie) | a = 2,0 m/s² (proche du profil stress) | a = 4,0 m/s² (profil nominal simulé, à vide) |
|---|---|---|---|
| 0,30 (max. du contrôleur) | 0,16 | 0,13 | 0,12 |
| 0,35 (max. simulé) | 0,20 | 0,15 | 0,14 |
| 0,50 (hypothèse d'un robot plus rapide) | 0,33 | 0,24 | 0,21 |

Ces valeurs **ne garantissent rien sur le robot physique**. Sont inconnus : décélération réelle sur le vinyle en charge, avec la pile portée (D0 impose ≤ 1 m/s², voir [04](04-matrice-manipulation.md)) ; latence réelle de la chaîne LiDAR → calcul → moteurs ; temps de traitement embarqué ; comportement des Mecanum au freinage. La zone d'arrêt implémentée (`autonomy/lidar.py`) ajoute une marge de 0,08 m et un gonflement des obstacles de 0,15 m autour de chaque amas (le corps adverse n'est pas vu). Ces marges sont du même ordre que la distance d'arrêt elle-même.

**Effet sur le score** : une zone d'arrêt plus large que nécessaire bloque le robot. Dans `full_blue_moving`, une seule piste a provoqué un arrêt de 8 s, puis l'abandon de la tâche (10 points au lieu de 18). La cause exacte n'a pas été analysée (essai unique).

## 3.4 Matrice des architectures

Légende de couverture : ● bonne, ◐ partielle, ○ nulle. Couverture = détection dans la direction indiquée pendant le mouvement correspondant.

| | A. LiDAR rotatif seul | A′. LiDAR seul + exclusion stratégique des PAMI (FAQ #78) | B. LiDAR + ToF bas directionnels (TF-Luna) | C. ToF directionnels sans LiDAR | D. LiDAR + caméras existantes | **E. LiDAR + ceinture ToF multizone basse (VL53L8CX)** |
|---|---|---|---|---|---|---|
| Robot adverse (mât) | ● 360°, jusqu'à ≈ 2,5 m | ● | ● | ◐ (seulement les corps ; mât invisible sous 350 mm) | ● | ● |
| Corps adverse sous 350 mm | ○ (inféré par gonflement de 0,15 m) | ○ | ◐ dans l'axe | ◐ dans l'axe | ◐ avant | ● à moins de ≈ 1 m |
| PAMI (150–175 mm, Ø ≥ 80 mm) | ○ | ○, mais collision évitée par le calendrier | ◐ seulement dans l'axe des faisceaux | ◐ | ◐ avant seulement, selon l'éclairage | ● à moins de ≈ 1 m sous 5 klx (gris) |
| Pierres déplacées, bordures | ○ | ○ | ● (à filtrer avec la carte) | ● | ◐ | ● (à filtrer) |
| Marche avant | ● LiDAR ; masquage bas par la pince ou la pierre | ● | ◐ (masquage par la pierre portée, voir § 3.5) | ◐ | ● | ◐ (même masquage) |
| Marche arrière | ● | ● | ● si capteurs arrière | ● | ○ | ● |
| Translation latérale (Mecanum) | ● | ● | ◐ (capteurs latéraux nécessaires) | ◐ | ○ | ● |
| Rotation (balayage de 0,34 m) | ● | ● | ◐ | ◐ | ○ | ● |
| Latence typique | 0,28–0,38 s | idem | ≈ 0,1 s (bas) | ≈ 0,1 s | 0,1–0,3 s plus le traitement | ≈ 0,3 s en 8 × 8 à 15 Hz ; 0,1 s en 4 × 4 |
| Localisation (F3) | ● (recalages actuels) | ● | ● | ○ (perte des recalages LiDAR) | ● | ● |
| Alignement fin (F4) | ○ | ○ | ◐ distance à la pile, mais spot de 2° sur des bords de carton | ◐ | ● (déjà utilisé) | ◐ profil de la pile en 8 × 8 |
| Calcul / intégration | existant | existant + preuve de calendrier | +1 UART ou I²C par capteur ; ≈ 8–16 capteurs | ≈ 16+ capteurs, logique de fusion | traitement d'image temps réel, sensible à l'éclairage | 6–8 modules I²C (adresses à réassigner) ou SPI ; filtrage du sol |
| Encombrement / montage | dans le mât (règle d'ouverture < 2 cm) | idem | petits modules ; garde au sol, à protéger des chocs | idem | — | modules de 6,4 × 3 mm sur carte ; capot protecteur |
| Dégradation | poussière, vibration du mât | idem | spot occulté, lentille rayée | idem | éblouissement, flou | lentille, diaphonie entre modules |
| Coût indicatif | existant (LD06 ≈ 69 $) | 0 | ≈ 27–36 € × N | ≈ 30 € × 16+ | 0 | ≈ 25 $ × 6–8 |
| Homologation (§ F.6, FAQ #78) | **probablement insuffisant** pour les PAMI | **dépend de la démonstration** ; marge réduite si le retour avant 85 s rate | plausible si la couverture est démontrée | risqué (pas de 360°, mât non vu) | ne doit pas être la fonction de sécurité principale | **la plus robuste sur le papier** |

**E — autres combinaisons examinées :**
- **E′, second LiDAR bas** (≈ 100 mm) : voit tout, mais la pince et la pierre masquent l'avant. Il faut filtrer les pierres et les bordures, et le montage est encombrant à cette hauteur. Non retenu en premier.
- **E″, LiDAR sur balise fixe ou dispositif déporté** (FAQ #365, #143) : vue de dessus de toute la table, PAMI compris. La liaison radio n'est pas fiable (retards d'environ 5 s rapportés). **C'est un complément, jamais la fonction de sécurité.**
- **Contacteurs ou surintensité moteur** : détection de collision, pas d'évitement. Utile comme dernière barrière et pour diagnostiquer un blocage (« mors bloqués », « collision_stalled »).

## 3.5 Angles morts et occultations par le robot

| Source d'occultation | Hauteur | Capteurs affectés |
|---|---|---|
| Mors et traverse de la pince (en bas pendant l'approche) | 33–77 mm au niveau 1 ; jusqu'à 305 mm | ToF bas avant |
| Pierre tenue | 0–110 mm (niveau 1) à 227–337 mm (dégagement) | ToF bas avant ; jamais le LiDAR (390 mm) |
| **Pile portée (D0)** | 0–340 mm sur toute la largeur avant | **tous les capteurs avant sous 340 mm** : il reste le LiDAR |
| Mât et plaque ArUco | au-dessus de 395 mm | aucun dans le modèle ; le mât réel doit être vérifié |

Conséquence : avec une pile portée, l'avant bas est aveugle. Il faut soit des capteurs placés sur les flancs des mors (sous la pierre, entre les patins), soit une vitesse réduite avec arrêt sur le seul LiDAR, soit une démonstration de calendrier (A′).

## 3.6 Recommandation capteurs (à confirmer par les expériences)

1. **Garder le LiDAR rotatif** pour F1 et F3. Rien ne le remplace pour le mât adverse à 360° ni pour les recalages.
2. **Choisir entre E (ceinture VL53L8CX basse) et A′ (exclusion stratégique des PAMI)** après la réponse des arbitres et les essais P4 et P5. E est plus robuste pour l'homologation et couvre aussi les pierres déplacées. A′ coûte 0 € mais contraint la stratégie : le robot doit être arrêté en zone avant 85 s, ce qui coûte environ 10 s de match.
3. **TF-Luna** : plutôt pour **F4 ou F3** (distance à la bordure, à la pile, à une construction) que pour F2. Le spot étroit, la zone aveugle de 20 cm et la sensibilité aux bords le rendent mal adapté à un PAMI de 80 mm de large.
4. **Ne pas utiliser la caméra comme capteur de sécurité.** Elle reste l'outil d'alignement.

# 4. Matrice des architectures de manipulation et de transport

Statuts : **[implémenté]** présent dans le simulateur ; **[non simulé]** concept, absent du simulateur ; **[extension]** demande une modification du simulateur avant toute comparaison.
Les temps marqués **[hyp]** sont des hypothèses dérivées du cycle mesuré (≈ 26 s par pierre, voir [01 § 1.7](01-etat-de-reference.md#17-chronologie-mesurée-dun-match-représentatif)). Ce ne sont pas des mesures.

Références réglementaires : jeu § E.1 (constructions), § E.2 (Graal) ; général § F.3 (périmètre et hauteur). Interprétations I-4 à I-9 : voir [02](02-reglement-homologation.md).

## 4.1 Synthèse

| Var. | Principe | Pierres / trajet | Trajets pour un mur | Nouveau matériel | Points visés par trajet | Statut | Risque principal |
|---|---|---|---|---|---|---|---|
| A | Pince actuelle, une pierre | 1 | 3 | — | 1 (+5 au 3ᵉ) | [implémenté] | cycle de 26 s, 3 aller-retour |
| B | Pince actuelle optimisée (séquence, tolérances, dépose) | 1 | 3 | patins de centrage, capteur d'ouverture | idem A, plus rapide | [extension] tolérances | gain plafonné par 3 cycles par mur |
| C | 2 pierres empilées (retenue haute ou pierre posée sur la pierre tenue) | 2 | 2 | cliquet ou retenue supérieure, ou aucun | 2 (+5) | [non simulé] | stabilité de la pierre libre |
| **D0** | **Pile entière tenue par la pierre du bas, levée ≤ 10 mm** | **3** | **1** | **aucun en principe** | **8 (mur complet)** | [extension] | basculement, hauteur 340–350 mm, règle I-6 |
| D1 | Pile entière avec mors hauts à 3 patins | 3 | 1 | mors hauts, patins indépendants | 8 | [non simulé] | masse et encombrement des mors |
| D2 | Cage-poussoir : la pile glisse au sol, sans levage | 3 | 1 | cage en U passive | 8 | [non simulé] | frottement, déformation de la pile, cour encombrée |
| E | Mise debout d'une pierre (tour) | 1 | — | poignet de roulis ou butée de basculement | 6 (tour) | [non simulé] | mécanisme nouveau, précision dans un cercle de Ø 200 |
| F | Graal compatible pince et stockage en cour | — | — | Graal conçu pour la pince | 15–20 (Graal niv. 2–3) | [non simulé] | hors périmètre pierres ; règle I-9 |

**Ce qui décide** : D0, D1 et D2 suppriment deux aller-retours sur trois sans élargir l'emprise au sol. C'est la seule famille qui change l'ordre de grandeur du score, mais **elle dépend de l'interprétation I-6** (déplacement d'une pile complète). B est sûr et utile quelle que soit la suite, mais ne rapporte presque pas de points supplémentaires : il apporte surtout de la marge de temps.

## 4.2 Détail par variante

### A — Pince actuelle, une pierre par trajet [implémenté]

- **Actions** : pierres en zone, mur (8 points pour 3 trajets).
- **Séquence mesurée** : approche 5,1 s → alignement 8,2 s → prise 1,0 s → levage 1,1 s → transport 6,4 s → dépose 4,1 s, soit **≈ 26 s par pierre**. Le mur est terminé vers 76–88 s.
- **Gain de trajets** : référence.
- **Matériel et degrés de liberté** : levage et serrage (2 degrés de liberté).
- **Encombrement** : étude V3 à 1 183,6 / 1 251,6 / 1 397,5 mm (départ, ouvert, avec pierre) ; le modèle simulé est non conforme (≈ 1 521 mm, voir [01 § 1.1](01-etat-de-reference.md#11-géométrie-simulée)).
- **Mobilité et capteurs** : la pierre levée (227–337 mm) reste sous le plan LiDAR à 390 mm. La pince masque l'avant bas (voir [03](03-matrice-capteurs.md)).
- **Blocages observés** : « mors bloqués » ou « aucune pierre alignée » dans 4 tentatives sur 33. Effondrement du mur pendant le recul (m1). Mur poussé pendant le retour (m1 bleu).
- **Complexité logicielle** : déjà écrite.
- **Score** : 6 à 18 points mesurés (moyenne 15).

### B — Pince actuelle optimisée [extension : tolérances]

Leviers identifiés à partir du budget mesuré, par ordre de gain attendu :

| Levier | Poste visé | Hypothèse de gain [hyp] | Preuve nécessaire |
|---|---|---|---|
| Patins en V ou chanfreinés qui recentrent la pierre à la fermeture, pour une tolérance de capture de ±10 mm au lieu de ±3 mm, **sans augmenter l'ouverture** | alignement 8,2 s → 3–4 s | −4 à −5 s par pierre | essai physique de capture (P1) ; le simulateur doit d'abord paramétrer la tolérance (`gripper.gd` la code en dur à 3 mm) |
| Supprimer l'attente fixe de 1,3 s à l'ouverture, remplacée par un capteur de fin de course | dépose 4,1 s | −1 s | temps d'ouverture réel du servo (P1) |
| Ne pas remonter jusqu'au dégagement (282,5 mm) quand la dépose suit à un niveau inférieur ; descendre pendant le trajet | levage et dépose | −1 à −2 s | vérifier que le balayage reste sans collision |
| Point de rotation et trajet de transport optimisés, mors baissés ou rentrés pendant la rotation | transport 6,4 s | −1 à −2 s | simulation |
| Reprise de prise ±3 mm déjà implémentée | prise | stabilise | — |

- **Cycle visé** : ≈ 16–19 s par pierre [hyp]. Trois pierres en ≈ 50–57 s.
- **Effet sur le score** : le mur reste à 8 points. Le gain est de **25 à 30 s de marge**, de quoi absorber une prise ratée ou 1 à 2 pierres supplémentaires (+1 à +2 points), ou de libérer du temps pour une autre action (Graal).
- **Encombrement** : inchangé si les patins restent dans le volume actuel.
- **Risques** : un recentrage passif peut tourner ou pincer le carton (−30 points si l'élément est dégradé). Surface et effort des patins à mesurer.

### C — Deux pierres empilées [non simulé]

Deux réalisations possibles :
1. **C-a, cliquet de retenue supérieur** : prendre la pierre du haut (niveau 3) et la garder en position haute dans un cliquet, puis prendre la pierre du niveau 2 avec la pince. Déposer la pierre du dessous au niveau 1 du mur, puis la seconde au-dessus.
2. **C-b, pierre posée** : saisir la pierre du niveau 2 alors que la pierre du niveau 3 repose dessus, et transporter les deux en ne levant que de quelques millimètres.

- **Trajets** : 2 par mur au lieu de 3, soit 1 cycle économisé, ≈ 20–26 s [hyp].
- **Contraintes** : hauteur des objets manipulés ≤ 350 mm. Pour C-b, avec la pierre du niveau 2 levée de *h*, le sommet est à 220 + *h* mm, ce qui est sans difficulté. Emprise au sol inchangée.
- **Matériel** : C-a demande un cliquet ou une retenue, plus un capteur de présence. C-b ne demande rien.
- **Risques** : glissement ou basculement de la pierre libre à l'accélération et en rotation ; déformation du carton sous le cliquet.
- **Note** : le document de stratégie signale déjà, en simulation, une saisie accidentelle de deux pierres empilées.

### D0 — Pile entière, tenue par la pierre du bas [extension]

Une carrière, c'est 3 pierres horizontales empilées : **la forme exacte d'un mur** (jeu § E.1.b). La pince actuelle saisit la pierre du niveau 1 (centre à 55 mm) et lève l'ensemble de **5 à 10 mm**. Les deux pierres supérieures sont portées sans être serrées. La pile est posée dans une zone de mur, puis la pince s'ouvre.

- **Trajets** : **1 par mur**. Cycle estimé à ≈ 22–30 s par mur [hyp] : trajet 5 s, alignement 4–8 s, prise et levage 2 s, transport lent 8–10 s, dépose et recul 3–5 s.
- **Points** : 8 par trajet. Trois murs possibles en théorie (carrière arrière → `wall_diag_back`, carrière avant → `wall_diag_front`, carrière du fond → `wall_back`, à vérifier). La carrière centrale est disputée.
- **Hauteur** : 330 mm + levée ≤ 350 mm, soit **une levée ≤ 20 mm**, moins la tolérance des cartons (3 × 110 mm nominaux). Il faut mesurer des pierres réelles. Hors zone de construction, une levée de 10 mm laisse ≈ 10 mm de marge.
- **Emprise** : identique au transport d'une pierre (1 397,5 mm dans l'étude V3 avec pierre). Le stockage vertical ne coûte rien en périmètre.
- **Stabilité** : basculement vers l'avant ou l'arrière des deux pierres supérieures, qui forment un bloc de 220 × 110 mm reposant sur la pierre tenue. Pour un bloc rigide, le seuil théorique est d'environ g·(55/110) ≈ 4,9 m/s². Le glissement apparaît à μ·g, où μ (carton sur carton) est inconnu. L'accélération maximale du modèle nominal (≈ 4 m/s²) est du même ordre : **il faut limiter l'accélération en charge**, par exemple à ≤ 1 m/s², et mesurer μ et le basculement réels (essai P3).
- **Simulateur** : `gripper.gd` refuse aujourd'hui de lever une pierre qui porte d'autres corps (`payload_clear` → « levage bloqué »). Il faut une extension contrôlée : autoriser une charge posée et laisser la physique gérer les pierres libres. Le frottement carton/carton de Godot n'est pas calibré.
- **Capteurs** : la pile occupe l'avant du robot sur 0–340 mm. Les capteurs bas avant sont masqués et le LiDAR à 390 mm reste dégagé (voir [03](03-matrice-capteurs.md)).
- **Récupération** : si une pierre tombe, la poser telle quelle (+1 ou +2 points si elle reste en zone) et poursuivre. Ne pas tenter de la reprendre sans stratégie dédiée.
- **Complexité logicielle** : faible. Même machine d'états, avec niveau de prise 1, levée réduite, profil de vitesse doux et contrôle visuel de la pile avant et après.
- **Condition préalable** : confirmation réglementaire I-6.

### D1 — Pile entière, mors hauts à 3 patins [non simulé]

Même idée que D0, mais chaque pierre est serrée par ses extrémités grâce à un patin indépendant par niveau (ressorts). La pile peut alors être levée et transportée plus vite.
- **Avantages** : stabilité, vitesse de transport, dépose de la pile ou pierre par pierre.
- **Coûts** : mors de 330 mm de haut ; masse et rigidité de la traverse ; risque d'écraser le carton ; tolérance de hauteur entre les 3 pierres. La hauteur reste limitée à une levée ≤ 20 mm.
- **À considérer seulement si** D0 est validé sur la règle, mais instable en essai.

### D2 — Cage-poussoir [non simulé]

Un U passif devant le robot entoure la pile sur 3 côtés, à environ 120 mm du sol, et la fait glisser au sol jusqu'à la zone de mur. Il n'y a pas de levage.
- **Avantages** : aucun actionneur nouveau, hauteur 330 mm, très simple.
- **Risques** : frottement du carton sur le vinyle, jointures de table, déformation de la pile en virage, impossibilité de reculer sans laisser la pile. Pas de compatibilité directe avec la pince actuelle sans tout reconcevoir à l'avant.
- **Intérêt** : solution de repli si la pince ne peut pas porter la pile.

### E — Mise debout d'une pierre (tour) [non simulé]

- **Actions ouvertes** : tour (1 pierre verticale dans un cercle de Ø 200 mm, 1 + 5 = **6 points par pierre**, 4 zones de tour). Graal de niveau 3 sur une tour.
- **Principes possibles** : (E1) poignet de roulis à 90° autour de l'axe avant, avec une pierre tenue par ses extrémités qui se retrouvent en haut et en bas, ce qui impose de la reprendre autrement ; (E2) basculement contre une butée fixe du robot : on pose une extrémité, puis on pousse ; (E3) prise par les grandes faces avec une pince dédiée.
- **Hauteur** : une pierre debout fait 320 mm (≤ 350 mm) et peut être transportée ainsi.
- **Points** : 6 par trajet, contre ≈ 2,7 par trajet pour un mur en variante A. Avec un cycle estimé à ≈ 30 s [hyp], deux à trois tours tiennent dans un match.
- **Porte** (+20 points) : nécessite deux pierres debout puis un linteau posé entre 320 et 430 mm. Contrainte de hauteur des actionneurs (I-8) : **non recommandée à ce stade**.
- **Risques** : mécanisme nouveau, précision de pose (cercle de 200 mm pour un pied de 110 × 110 mm), chute de la tour au recul.
- **Preuve nécessaire** : maquette en carton du basculement E2, sans moteur, avant tout dessin (essai P6).

### F — Autres propositions simples identifiées

1. **Graal compatible pince** : le Graal est fabriqué par l'équipe (§ D.4) et peut donc être dessiné pour être saisi par la pince (largeur de prise de 320 mm). Posé sur deux pierres (niveau 2, 15 points) ou sur notre mur (niveau 3, 20 points). Le niveau 3 demande de le poser à 330 mm, ce qui entre en conflit avec la hauteur de 350 mm des actionneurs. Le niveau 2, posé sur deux pierres dont le sommet est à 220 mm, est plus réaliste. Mais ces deux pierres ne peuvent plus recevoir de troisième pierre : il faut donc soit une pile de deux pierres réservée au Graal, soit renoncer au mur. **Décision d'équipe** (voir [08](08-inconnues-et-decisions.md)).
2. **Stockage en cour** (jusqu'à 3 pierres, § E.1.b) : utile pour préparer une tour ou une porte. Ne rapporte rien seul.
3. **Garde de retour** : réserver le temps de retour mesuré (≈ 10 s), plus une marge, avant d'autoriser une nouvelle pierre. Coût nul, gain de 5 points dans 2 matchs sur 10 de la série.

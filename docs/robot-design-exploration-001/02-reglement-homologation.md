# 2. Règlement et homologation

## 2.1 Documents utilisés

Archive locale relevée le 10 novembre 2026 (`../docs/official/Eurobot-2027/`, **hors du dépôt the-matrix**, dans le dossier parent `CDR_STL`), avec les empreintes SHA-256 de `SHA256SUMS` :

| Document | Version | Fichier |
|---|---|---|
| Règlement Eurobot et Eurobot Junior 2027 (jeu) | **OFFICIELLE 1.0** | `pdf/Eurobot2027_Rules_FR.pdf` (sha256 `66ade856…`) |
| Règlement général Eurobot (Senior) | **OFFICIELLE 1.4** | `pdf/Eurobot_General_Rules_SR_FR.pdf` (sha256 `ca628664…`) |
| Tapis et accessoires | archive officielle | `playmat/table.svg`, `table_FINALE_1.0.pdf` |
| FAQ (extrait PAMI) | photographie datée | `FAQ-2027-PAMI.md` |

Les citations ci-dessous proviennent des extractions Markdown. **Le PDF fait foi.** La vérification en ligne des versions plus récentes et de la FAQ est présentée au § 2.6.

## 2.2 Évitement et homologation

| Règle | Référence | Ce qu'elle exige explicitement |
|---|---|---|
| Système d'évitement | Général § F.6, « Système d'évitement d'obstacles » | Équiper le robot d'un système de détection **des robots et PAMI adverses**, destiné à empêcher les collisions. Le système est « systématiquement vérifié lors de l'homologation ». |
| Homologation dynamique | Général § I.3.b | Sans adversaire : en 100 s, le robot et les PAMI sortent de leur zone de départ et le robot valide au moins une action. Vérification de fonctionnalités dont « évitement des adversaires ». |
| Pénalité | Général § H.4 | Système d'évitement non fonctionnel : avertissement, puis −30 points |
| Disqualification | Général § H.4 | Désactivation volontaire des systèmes d'évitement |
| Arrêt d'urgence | Général § F.4.c | L'évitement peut rester alimenté après l'appui sur l'arrêt d'urgence |
| Mât de balise | Général § F.6, « Support de balise embarquée » | Sommet à 430 ± 5 mm, section entre Ø 70 et 100 × 100 mm, plein et opaque, « le moins évidé possible entre 350 mm et le sommet ». Pour un dispositif tournant, la partie retirée doit faire moins de 2 cm de haut. Le support n'accueille que des systèmes de détection et de télécommunication |
| Hauteur des PAMI | Général § F.7 | PAMI plus grand qu'un cylindre de Ø 80 × 150 mm ; altitude déployée limitée à 175 mm |
| Visibilité | Général § F.6 | Il est « vivement recommandé (mais non-obligatoire) » de fermer les espaces vides des robots pour faciliter leur détection |

**Pas de distance d'arrêt réglementaire.** Les documents lus ne fixent ni distance d'arrêt, ni vitesse, ni hauteur ou technologie de capteur. La vérification est laissée à l'appréciation des arbitres pendant l'homologation. Les distances données dans ce dossier sont des **calculs d'ingénierie**, pas des exigences.

**Interprétations qui modifient les recommandations :**
- *I-1. Le robot doit détecter les PAMI adverses* (§ F.6, texte explicite). Un PAMI mesure entre 150 et 175 mm de haut et ne porte pas de mât (§ F.7). **Un LiDAR à 390 mm ne peut pas le voir.** Les modalités de vérification restent à confirmer avec les arbitres : simple démonstration avec un robot, ou test explicite avec un PAMI ou un obstacle bas. C'est le point réglementaire le plus déterminant pour le choix des capteurs. La FAQ #78 admet une exemption si la stratégie rend la collision avec un PAMI impossible (voir § 2.6).
- *I-2.* Le mât adverse est, par construction réglementaire, la seule cible garantie présente à la hauteur d'un LiDAR placé au sommet. Le corps adverse sous 350 mm peut avoir n'importe quelle forme, éventuellement ajourée.
- *I-3.* Les PAMI ne peuvent quitter leur zone qu'à partir de 85 s (jeu § E.4.b). Le risque de rencontrer un PAMI adverse est donc concentré sur les 15 dernières secondes, pendant notre retour en salle du trône.

## 2.3 Dimensions du robot et de ses extensions

| Règle | Référence | Contenu |
|---|---|---|
| Périmètre | Général § F.3 | Enveloppe convexe de la projection verticale : ≤ 1 200 mm au départ, ≤ 1 400 mm totalement déployé, à tout instant |
| Hauteur | Général § F.3 | Robot **et objets manipulés** ≤ 350 mm à tout instant (bouton d'arrêt d'urgence jusqu'à 375 mm). Le mât de balise et les capteurs intégrés sous le mât sont exclus |
| Éléments de jeu hors gabarit | Jeu § E.1.b | Les éléments de jeu peuvent dépasser la limite de hauteur, mais seulement dans les zones de construction et les limites du château. Les actionneurs respectent toujours la limite de hauteur |
| Pièces perdues | Général § F.1, § H.4 | Rien ne doit rester sur la table hormis les éléments de jeu. Perte de pièce : −20 points |
| Zone de départ | Jeu § D.3 | Salle du trône de 500 × 500 mm ; projection verticale entièrement dans la zone |

**Interprétations :**
- *I-4. Une pierre tenue compte-t-elle dans le périmètre ?* Le règlement parle de la « projection verticale » du robot, sans mentionner les objets tenus. En revanche, la hauteur inclut explicitement « les objets manipulés ». L'étude V3 juge ce point « réglementairement ambigu ». Le robot réel serait à 1 397,5 mm avec pierre, soit 2,5 mm de marge : **la réponse décide de la faisabilité de toute variante de transport**. Une question aux arbitres est nécessaire.
- *I-5.* Une pile de 3 pierres mesure 330 mm. Transportée posée au sol, elle respecte les 350 mm. Levée de plus de 20 mm hors d'une zone de construction, elle les dépasse. Une pierre debout mesure 320 mm et respecte la limite en transport.

## 2.4 Actions et comptabilisation

Jeu § E et § F (v1.0) :

| Action | Points | Conditions clés | Simulée ? |
|---|---|---|---|
| Pierre dans une zone de construction | 1 / pierre | tout ou partie de la projection verticale dans la zone, **ou sur une pierre déjà valide** | oui (score hors ligne ; la règle « sur une pierre valide » n'est pas implémentée) |
| Mur | +5 | 3 pierres horizontales empilées dans une zone rectangulaire de mur (200 × 400 mm) | oui |
| Tour | +5 | 1 pierre verticale dans une zone circulaire de Ø 200 mm | non : la pince ne peut pas dresser une pierre |
| Porte | +20 | 2 pierres verticales surmontées d'une pierre horizontale, dans une zone de mur ; **une seule porte par château** | non |
| Unicité | — | une seule construction comptée par zone ; une pierre ne compte que pour une construction | — |
| Élément contrôlé à la fin | 0 | « Un élément toujours contrôlé par un robot à l'issue du match ne sera pas comptabilisé » | non vérifié par `scoring.py` |
| Stockage | — | « il sera possible de stocker jusqu'à 3 pierres dans la cour du château » | — |
| Vol de pierres | −50 min. | autorisé seulement si toutes les carrières sont vides et sans détruire le château adverse | — |
| Graal présent dans le château | 5 | objet fabriqué par l'équipe, posé en salle du trône pendant la préparation | non |
| Graal élevé | +5 / niveau | niv. 1 = sur 1 pierre horizontale ; 2 = 2 pierres ; **3 = 3 pierres horizontales (un mur) ou 1 verticale (une tour)** ; 4 = toit du robot à plus de 30 cm, libre de tout actionneur | non |
| Retour du roi | 5 / 10 | partiellement ou totalement dans la salle du trône | oui |
| Douves (PAMI) | 5 / douve | phase d'attaque entre 85 et 100 s | non |
| Attaque de PAMI | 5 | | non |
| Boulets | 5 (+15 si au moins 3) | dans la cour du château adverse | non |

Zones de l'équipe jaune lues dans `table.svg` (`autonomy/field.py`) : **5 zones de mur et 4 zones de tour**. Carrières : 4 de notre côté (12 pierres) et 2 sur l'axe central, partagées ou disputées (6 pierres).

**Interprétations :**
- *I-6. Transport d'une pile complète.* Une carrière contient 3 pierres horizontales empilées, soit exactement la forme d'un mur. Aucune règle lue n'interdit de déplacer une pile complète ni n'exige une pose pierre par pierre. Le mur est jugé sur son état final. La FAQ #198 (aucune limite au nombre de pierres portées) va dans ce sens, sans traiter le cas précis. **Une confirmation écrite des arbitres est nécessaire avant d'investir** (voir [08](08-inconnues-et-decisions.md)).
- *I-7. Stockage embarqué.* La phrase sur le stockage concerne la cour du château, pas le robot. La FAQ #198 confirme qu'il n'y a aucune limite au nombre de pierres portées. La hauteur et le périmètre s'appliquent toujours.
- *I-8. Porte.* La pierre horizontale supérieure repose sur deux pierres debout de 320 mm : sa face inférieure est à 320 mm et sa face supérieure à 430 mm. La placer sans qu'un actionneur dépasse 350 mm demande une pose par le dessous, par exemple une fourche à 320 mm, ou une autre astuce. **C'est probablement la variante la plus difficile du règlement.**
- *I-9. Graal.* Il n'a pas le droit de sortir de la cour du château. Un Graal porté sur le toit du robot (niveau 4) n'est donc envisageable que si le robot reste dans le château pendant qu'il le porte. Le Graal sur notre mur (niveau 3) vaudrait 20 points, soit plus que le mur lui-même (8). Cette piste sort du périmètre « pierres », mais l'équipe doit l'arbitrer (voir [08](08-inconnues-et-decisions.md)).

## 2.5 Contraintes sur les objets transportés

- Pierre en carton 320 × 110 × 110 mm (modèle RAJA BLFA01 ou équivalent), **environ 90 g**. « La densité des matériaux utilisés peut varier d'un organisateur à l'autre » (jeu § G.2) : le serrage et le frottement doivent tolérer une variation significative de masse et de rigidité.
- Tag ArUco 13 sur les 4 grandes faces. Les tags 0 à 50 sont interdits aux équipes (général § G.6).
- Pénalité de −30 points pour dégradation d'un élément de jeu (§ H.4) : le serrage du carton doit être maîtrisé.
- Interdiction de leurrer l'adversaire avec des objets ressemblant aux éléments de jeu (§ F.6). À garder en tête si l'on conçoit un Graal ou un magasin ressemblant à une pierre.

## 2.6 Précisions officielles et versions plus récentes (vérifiées le 19/12/2026)

**Versions.** La page Eurobot 2027 (dernière publication le 17/10/2026) renvoie aux mêmes fichiers que l'archive locale. Les fichiers PDF en ligne ont la même taille, à l'octet près, que les copies locales. Aucun erratum ni « document complémentaire » n'est publié. La checklist d'homologation est toujours annoncée « soon ». Le mémento d'homologation de la Coupe de France est indiqué « à venir ». Le site de la Coupe de France affiche le règlement général en « 1.3 » mais renvoie au PDF qui porte « 1.4 » : c'est probablement une étiquette non mise à jour, à vérifier dans le PDF.

**FAQ (réponses d'arbitre référent marquées « meilleure réponse », paraphrasées).** Les dates affichées n'ont pas d'année ; elles sont supposées en 2026.

| FAQ | Sujet | Réponse | Effet sur l'étude |
|---|---|---|---|
| [#78](https://www.eurobot.org/faq/78/precision-lobligation-systeme-devitement-lhomologation) (23/09) | Évitement des PAMI | L'obligation de détecter robots et PAMI est confirmée et vérifiée à l'homologation. Si l'équipe démontre que sa stratégie rend toute collision avec un PAMI impossible, l'exemption « devrait normalement » être acceptée. Aucune distance, hauteur ou procédure n'est donnée | Ouvre une alternative aux capteurs bas : une **exclusion par la stratégie**, par exemple être arrêté en zone avant 85 s. Voir [03](03-matrice-capteurs.md) |
| [#365](https://www.eurobot.org/faq/365/balise-mounted-robots-opponent-avoidance-system-homologation) (27/11) | LiDAR sur balise fixe pour l'évitement | Autorisé. Un commentaire non officiel signale des liaisons radio saturées (retards d'environ 5 s observés) | Complément possible, pas une fonction de sécurité principale |
| [#198](https://www.eurobot.org/faq/198/limite-sur-le-nombre-de-pierres-portees) (08/10) | Nombre de pierres portées | Le règlement ne fixe **aucune limite** | Confirme I-7. Les variantes C et D ne sont pas interdites par principe |
| [#335](https://www.eurobot.org/faq/335/pierres-portees-robot-tout-etant-dans-cour-sont-considerees) (12/11, éditée le 19/11) | Pierres portées dans la cour | Seules les pierres posées au sol de la cour comptent dans la limite de 3 ; une pierre contrôlée par le robot ou dans une construction ne compte pas | Le transport de pile n'entre pas en conflit avec la limite de stockage |
| [#12](https://www.eurobot.org/faq/12/storing-stones-in-courtyard) (20/09) | Stockage en cour | Jusqu'à 3 pierres ; au-delà, anti-jeu et retrait de points | — |
| [#412](https://www.eurobot.org/faq/412/pushing-game-element-outside-the-stone-quarry-grail-limits) (~12/12) | Pousser hors carrière, Graal | Stocker hors de la cour n'est pas interdit, dans le respect du fair-play ; points comptés en fin de match. Graal niveau 4 : le Graal doit être sur le robot ; l'arbitre peut le soulever pour vérifier qu'il n'est pas contrôlé | — |
| [#106](https://www.eurobot.org/faq/106), [#281](https://www.eurobot.org/faq/281/question-about-the-height-limit), [#374](https://www.eurobot.org/faq/374/depassement-limite-hauteur-elements-partie-projection-entier) (24/09 → 08/12) | Hauteur | Actionneurs ≤ 350 mm en permanence. Dépassement toléré pour un élément de jeu seulement si **toute sa projection** est dans le château, et pour l'élément seulement, pas pour le robot qui le porte | Confirme I-5. Une pile portée hors du château doit rester ≤ 350 mm. Une porte (I-8) reste difficile |
| [#229](https://www.eurobot.org/faq/229/position-des-pierres-verticales-de-la-porte) (12/10) | Porte | Aucun espacement imposé entre les deux pierres verticales | — |
| #4, #96 (28/09) | Hauteur des tours et portes | Règles de hauteur révisées dans la version finale ; relire le règlement officiel | — |
| [#406](https://www.eurobot.org/faq/406/stealing-conditions), [#36](https://www.eurobot.org/faq/36/quand-une-carriere-de-pierre-est-elle-consideree-comme-vide) | Vol | Interdit tant qu'il reste un stock ; une carrière est vide quand elle ne contient plus de pierre. Vol non autorisé : −50 à −100 points | Enlever une pile entière vide une carrière : effet sur le droit de vol adverse à considérer |

**Toujours non traité par la FAQ :** une distance d'arrêt, une hauteur de capteur, le protocole du test d'évitement, le traitement d'une pierre tenue dans le périmètre de 1 400 mm (I-4), le déplacement d'une pile complète vers un mur (I-6, seulement indirectement couvert par #198).

Toute réponse de FAQ émanant d'un arbitre référent est officielle pour l'arbitrage et l'homologation (jeu § A). Les questions à poser aux arbitres sont listées dans [08](08-inconnues-et-decisions.md#questions-aux-arbitres).

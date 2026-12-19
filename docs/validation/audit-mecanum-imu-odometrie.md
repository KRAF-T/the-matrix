# Audit du simulateur Eurobot 2027 · Roues Mecanum, IMU et odométrie

**19 décembre 2026** · [KRAF-T/the-matrix, révision e56cbcf](https://github.com/KRAF-T/the-matrix/commit/e56cbcf031683b899400c4bc3895aaa8635340bb) · Godot 4.8 stable 6b1d9928d, Python 3.12.16, Linux x86-64, OpenCV 4.14.0.94 pour les tests Python. La documentation du projet mentionne Godot 4.7.1. Essais réalisés sur des copies locales avec l’assistance de ChatGPT et Codex. Les modifications citées sont des expériences locales. Cette contribution est uniquement documentaire.

## Synthèse pour la revue

**L’écart de gabarit entre les deux robots est le premier point à régler avant un duel avec le profil Rev D.** La configuration par défaut masque cet écart. Trois autres constats portent sur les essais de reprise d’adhérence, de poussée et de démarrage sans affichage. Les essais sur les profils `ideal`, `nominal` et `stress` concernent le commit `e56cbcf`. Ils ne qualifient ni le modèle d’efforts proposé dans la [PR #13](https://github.com/KRAF-T/the-matrix/pull/13), ni un robot réel.

Il est possible de comparer deux programmes dès maintenant avec un gabarit commun et des réglages identiques. Pour préserver la compatibilité des stratégies, conserver le plafond de commande actuel par défaut et tester les vitesses supérieures dans une configuration dédiée. La validation matérielle nécessite encore des mesures de roulage.

## 1. Quatre constats reproduits

| Priorité | Constat et conséquence | Vérification locale |
|---|---|---|
| Haute pour la validation | Le scénario de reprise d’adhérence laisse le facteur de surface à 0,35 jusqu’au terme. La ligne `recovery` du tableau publié ne se reproduit pas sur cette révision. | Modifier la configuration active au pas 90 rétablit le facteur 1 et fait passer les assertions des trois profils. |
| Haute si le gabarit change | Seul le jaune applique la dimension de châssis configurée à sa boîte de collision. Avec les dimensions par défaut, l’écart disparaît. | Avec la configuration de test du dépôt, jaune 270 × 200 × 290 mm, bleu 280 × 220 × 300 mm dans l’ordre Godot X, Y, Z. Après correction les deux ont le premier gabarit. |
| Moyenne pour la mécanique | Le test de poussée latérale mesure la pierre 0 tandis que la première collision observée est avec la pierre 1. | 2 mm de déplacement de la cible, seuil supérieur à 20 mm. Deux répétitions isolées donnent 974 mm. Le test modifié vérifie aussi le sens de poussée. |
| Haute pour le démarrage sans écran | Le programme de démonstration attend deux flux vidéo sans rendu. Le test Python recherche aussi un ancien message de fin. | Avec délai prolongé, 9 contrôles passent et les 2 caméras échouent. Avec le profil sans caméra et le résumé actuel, les deux processus passent, en 20,3 s réelles pour le test. |

### Conditions de reproduction et pistes de correction

**Reprise d’adhérence.** [Le modèle moteur](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/drivetrain.gd#L16-L18) copie le dictionnaire en profondeur. [Le scénario](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/validation/dynamics_scenarios.gd#L44-L70) modifie ensuite le dictionnaire initial. Pour le contrôle local, au pas 90 du scénario `recovery`, remplacer `cfg.surface_zones = []` par `arena.drivetrain.config.surface_zones = []` dans le banc uniquement. Sur le profil nominal, l’écart final passe de **213,54 à 107,16 mm**, ce qui reproduit la valeur du [rapport existant](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/docs/dynamics-validation.md). Ce n’est pas un gain de précision du robot. La seconde moitié de l’essai retrouve enfin l’adhérence prévue. Les biais et les générateurs aléatoires continuent d’un scénario au suivant. Pour rendre chaque essai indépendant, réinitialiser aussi le temps des capteurs, les séquences et les graines, ou conserver explicitement l’ordre de la série.

**Gabarit.** Comparer [le jaune](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/arena.gd#L965-L979) et [le bleu](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/arena.gd#L1039-L1050). Le correctif aligne la collision du châssis et les dimensions en plan de sa plaque. Il ne rend pas toute la géométrie paramétrique. [L’empreinte utilisée par le programme de référence et le score](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/autonomy/field.py#L111-L119) reste fixe avec la pince. Vérifier cette empreinte avant un duel sur un gabarit personnalisé.

**Contrôle ciblé sur la PR #13, commit [bb14889](https://github.com/KRAF-T/the-matrix/blob/bb14889d7a14c6be167d88cbbc83f7454e7b63f9/arena.gd#L1044-L1055).** En mode dual avec [le profil Rev D](https://github.com/KRAF-T/the-matrix/blob/bb14889d7a14c6be167d88cbbc83f7454e7b63f9/examples/configs/revd.json#L61-L65), la boîte principale du jaune mesure 300 × 220 × 300 mm et celle du bleu 280 × 220 × 300 mm. Le bleu conserve donc 20 mm de moins en largeur. Après utilisation de `chassis_dimensions` pour les deux boîtes et recentrage vertical à la demi-hauteur, les deux boîtes mesurent 300 × 220 × 300 mm. Il faut comparer les boîtes de collision indépendamment des maillages visuels et de l’empreinte de score. Ce contrôle ne valide pas toute la PR #13.

**Poussée.** [Le test existant](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/tests/mecanum.gd#L69-L86) enchaîne plusieurs manœuvres dans la même scène. La pierre visée s’était déjà déplacée de son emplacement initial. L’instrumentation a aussi montré une pierre descendant sous le plateau après le repositionnement du robot. Après retrait des autres pierres, neutralisation des collisions adverses et réinitialisation de la pose et de la vitesse de la cible, l’essai isolé démontre que le mécanisme de poussée fonctionne sur une cible seule. Il reste utile de garder une régression séparée avec la pile et de vérifier les pénétrations au repositionnement. Rien ici ne prouve que les pierres traversent la table en match normal.

**Démarrage.** [Le programme d’exemple](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/examples/match_starter/main.py#L72-L91) exige les caméras embarquée et latérale, même en leur absence. [Le test](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/tests/python/test_match_starter_integration.py#L15-L43) attend aussi le texte obsolète `state=STOP`. La variante testée attend le résumé des neuf contrôles réussis, porte le délai de communication du test de 20 à 75 s réelles, conserve le contrôle de toutes les caméras déclarées et sélectionne explicitement un profil qui les désactive pour cet essai.

## 2. IMU simulée

[Le modèle six axes](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/imu.gd#L41-L82) dérive la pose réelle du point de montage, y compris le bras de levier. La vitesse angulaire provient du changement d’orientation. L’accéléromètre donne la force spécifique dans le repère du capteur, avec environ +g sur Z à plat au repos. Une roue qui tourne dans le vide ne produit donc pas directement une fausse accélération de la caisse. La base reste plane. Les effets de roulis, de tangage et de déformation du montage ne sont pas générés par ce mouvement.

La configuration de référence place l’IMU à l’origine et l’aligne avec la caisse. Son [paramétrage](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/dynamics_profiles.json#L35-L62) inclut biais, bruit, marche aléatoire et retard. Le code sait aussi appliquer échelle, vibration, saturation et quantification, absentes des réglages nominaux. Le seul biais Z constant de 0,002 rad/s représenterait **11,46° sur 100 s** sans compensation. La stratégie [estime le biais au repos](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/autonomy/imu.py#L50-L80) et [peut le réajuster](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/autonomy/estimator.py#L168-L203). Les 11,46° ne prédisent donc pas l’erreur du programme complet.

### Ce que voit réellement un programme

- À 120 Hz de physique, [l’ordonnanceur](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/sensor_scheduler.gd#L23-L40) fournit 100 mesures par seconde en moyenne. Sur l’essai latéral nominal, le journal contient 117 intervalles de 8,33 ms et 30 de 16,67 ms entre mesures IMU distinctes livrées. Intégrer les horodatages d’acquisition, même quand les numéros de séquence se suivent.
- Le retard nominal de 10 ms devient **16,67 ms** avant mise à disposition dans la file de la scène, car [la livraison se fait par pas physiques](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/arena.gd#L1929-L1935). Le profil stress à 40 ms passe à 41,67 ms. S’ajoutent ensuite le sondage du SDK et le temps de calcul. Le temps simulé et le temps réel sont distincts.
- Une sonde locale impose au modèle idéal un saut de vitesse de 0,24 m/s sur un pas. Le pic calculé à 120 Hz vaut 28,8 m/s². En décalant ce même saut sur les six phases possibles, le flux à 100 Hz voit le pic cinq fois et le manque une fois. C’est une démonstration synthétique de sous-échantillonnage, sans estimation de la fréquence des chocs réels. Avant de détecter un contact par seuil, essayer une moyenne sur l’intervalle d’acquisition ou une intégration de la variation de vitesse, puis comparer au filtrage matériel.
- Pour fusionner, consommer `measurements()` une fois. [Le cache](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/match_sdk/sensors.py#L73-L83) conserve le dernier échantillon et calcule son âge relativement au flux le plus récent. Si tous les flux se figent ensemble, cet âge peut rester faible. Comparer au temps de match et surveiller séparément les délais réels de communication.

## 3. Odométrie et glissement

Dans [le pont de commande](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/match_bridge.gd#L243-L260), le champ historique `odometry` contient la pose exacte de la scène. Il est retiré en mode capteurs. Pour un duel équitable, utiliser le SDK et les mesures. Le programme autonome [différencie les compteurs cumulés par identifiant de roue](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/autonomy/odometry.py#L72-L107) et [fusionne les incréments de cap](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/autonomy/estimator.py#L158-L219). Le poids gyro vaut par défaut 95 % quand les deux sources sont cohérentes. En fort désaccord, le gyro seul détermine le cap. La translation continue de venir des roues. Un défaut de traction commun aux quatre roues peut donc passer inaperçu.

**Mesures recalculées sur la révision d’origine.** Chaque scénario dure 1,5 s. Le calcul intègre les codeurs bruts avec la convention de fin de pas de [l’analyse du dépôt](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/validation/analyze_dynamics.py#L34-L69). La colonne synchrone compare cette estimation à la pose au même instant d’acquisition. La colonne de fin compare cette même estimation à la pose du dernier pas, comme dans le rapport du dépôt. Les valeurs sont des distances entre positions en millimètres, avant fusion et recalage externe.

| Scénario | Idéal synchrone | Nominal synchrone | Nominal fin | Stress synchrone | Stress fin |
|---|---:|---:|---:|---:|---:|
| Repos | 0,00 | 0,00 | 0,00 | 0,09 | 0,09 |
| Avance avec freinage | 0,09 | 7,40 | 7,40 | 66,87 | 66,87 |
| Translation latérale | 0,04 | 22,37 | 18,85 | 152,09 | 147,70 |
| Rotation pure | 0,00 | 0,67 | 0,69 | 17,64 | 18,42 |
| Translation et rotation combinées | 0,17 | 11,05 | 8,65 | 93,20 | 89,94 |
| Carré chronométré | 0,00 | 0,74 | 2,91 | 11,42 | 14,06 |
| Adhérence réduite | 221,77 | 214,81 | 213,54 | 228,49 | 226,46 |
| Glissement latéral forcé | 221,77 | 212,59 | 211,29 | 217,37 | 215,00 |
| Perte de traction sur une roue | 138,72 | 128,95 | 128,51 | 111,34 | 107,80 |
| Contact avec la bordure | 27,19 | 26,93 | 26,93 | 26,48 | 26,48 |
| Châssis bloqué, roues en rotation | 341,21 | 323,55 | 323,55 | 293,58 | 293,58 |
| Reprise d’adhérence avant correction | 221,77 | 214,81 | 213,54 | 228,50 | 226,46 |
| Charge transportée | 0,05 | 12,65 | 9,02 | 108,29 | 103,10 |

Le retard peut masquer une partie de l’erreur lorsque les roues surestiment l’avance. Les distances parcourues varient d’un scénario à l’autre. En rotation pure, la mesure du tableau porte sur le déplacement parasite du centre. L’écart de cap synchrone atteint 3,35° en nominal et 25,26° en stress. Le carré peut annuler une erreur systématique en fin de parcours. Ajouter l’écart maximal le long du trajet et l’erreur ramenée au mètre. Les cas de perte de traction et de blocage forcent un défaut même dans le profil idéal. À vitesse demandée égale, le profil stress peut parcourir moins de distance, ce qui explique qu’une erreur absolue plus petite ne suffise pas à le classer meilleur.

**Limite physique à discuter.** En glissement latéral forcé dans le profil idéal, les roues indiquent environ 341 mm et la caisse parcourt environ 119 mm. Une fois la vitesse stabilisée, l’accélération horizontale et le lacet peuvent être identiques à ceux d’une translation sans glissement. L’IMU reste utile sur les transitoires. Pour recaler la distance, exploiter la caméra fixe, les repères visuels ou des amers LiDAR avec leur géométrie réelle. Un résidu de cohérence des quatre roues nul ne garantit pas l’adhérence.

## 4. Roues, moteurs et rapprochement avec la base Mecanum

[Les équations directe et inverse](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/mecanum.gd) sont cohérentes. La saturation commune préserve les proportions d’une commande combinée avant application des gains moteurs. L’ordre est **FL, RL, FR, RR**, soit **FL, BL, FR, BR** avec la convention mécanique où B désigne le train arrière. Une commande vers la droite donne les signes +, −, −, +. Une rotation vers la gauche donne −, −, +, +. Le SDK expose `right` positif à droite, alors que le repère robot donne Y positif à gauche.

| Grandeur | Référence sur `main` au commit `e56cbcf` | Conséquence pour les essais |
|---|---|---|
| Roue | Rayon 42 mm, diamètre 84 mm | Pour les roues Ø60 mm du châssis Rev D, utiliser 30 mm et remesurer le rayon roulant sous charge. |
| Géométrie | Demi-voie 121,5 mm et demi-empattement 92 mm | Mesurer entre les centres des roues. Le bras cinématique vaut ici 213,5 mm. |
| Codeur | 1 024 ticks par tour de roue, soit 0,258 mm de périphérie par tick | Identifier le côté moteur ou sortie et la résolution effectivement transmise. Vérifier le rapport par un tour complet. |
| Vitesse | Consigne périphérique plafonnée à 0,35 m/s, virage demandé jusqu’à 1,6 rad/s | À rayon 42 mm, la consigne est plafonnée à 8,33 rad/s. Le seuil moteur nominal de 18 rad/s ne limite pas la commande standard. |
| Transmission | Retard 25 ms, rampes 70 et 95 rad/s², gains et adhérence par roue | Ajuster avec des échelons à vide et en charge. La limite de courant réelle, le couple et la masse ne sont pas résolus par ce modèle. |

### Objectifs de roulage et profil Rev D

La [PR #13](https://github.com/KRAF-T/the-matrix/blob/bb14889d7a14c6be167d88cbbc83f7454e7b63f9/docs/wheel-imu-dynamics.md) propose un modèle d’efforts optionnel avec roues de 60 mm, transmission 20/80, moteurs GL30 KV290 et limite de 4 A de phase. La configuration propose 6 kg, une voie de 250 mm et un empattement de 220 mm à confirmer. Les observations sur le modèle cinématique précédent s’appliquent aux profils testés sur `main`. Les valeurs ci-dessous servent à dimensionner une future plage de commande du profil Rev D.

| Cas | Vitesse périphérique | Vitesse angulaire de roue | Régime moteur approximatif |
|---|---:|---:|---:|
| Plage usuelle visée | 1,0 à 1,2 m/s | 33,3 à 40 rad/s | 1 273 à 1 528 tr/min |
| Pointe souhaitée | 1,5 m/s | 50 rad/s | 1 910 tr/min |
| Point nominal moteur de référence à 12 V | 1,56 m/s | 52,1 rad/s | 1 990 tr/min |

Calcul en translation pure, rayon de 0,030 m et réduction 4:1. La vitesse périphérique vaut le rayon multiplié par la vitesse angulaire de roue. La vitesse au sol dépend du glissement. **La vitesse maximale réelle reste à mesurer sous charge.** Le point à 1 990 tr/min est celui du dossier d’équipe Rev D, édition 1.1 du 9 décembre 2026.

Le [plafond des consignes](https://github.com/KRAF-T/the-matrix/blob/bb14889d7a14c6be167d88cbbc83f7454e7b63f9/arena.gd#L35-L37) reste fixé à 0,35 m/s dans la PR #13. Le conserver par défaut évite de changer le comportement des stratégies existantes. Pour le rendre configurable, vérifier les deux commandes `drive()` et `set_wheels()`, la saturation des consignes combinées et les hypothèses du contrôleur de navigation. Un changement du rayon seul ne débloque pas ces vitesses.

**Essai sur le modèle de transmission cinématique seul, roues de 84 mm.** Après une seconde à pleine consigne avant, sans collision ni charge, le profil nominal donne 0,3357 m/s et un lacet de +0,00827 rad/s. Après une consigne nulle, la somme des incréments vers l’avant dans le repère mobile vaut encore **21,7 mm**. En stress, elle vaut 27,7 mm. Le retard et les rampes restent actifs. L’expiration de commande à 0,5 s simulée est un délai distinct. Ces valeurs ne fixent aucune distance de sécurité matérielle.

## 5. Conséquences pour les matchs à deux programmes

Un seul Godot et deux processus de confiance sur la même machine suffisent. [Le superviseur](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/match_supervisor.py#L233-L258) attribue une équipe, deux ports et un jeton à chaque programme. [Le SDK](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/match_sdk/client.py#L53-L75) utilise la boucle locale. Il n’est pas prévu pour deux postes distants en accès direct. Une déconnexion annule la consigne du robot concerné. Le freinage dépend ensuite du profil. Une sortie en erreur d’un processus fait échouer le match supervisé. Les jetons n’isolent pas des programmes malveillants exécutés par le même utilisateur.

| Équipe | Commande | Caméras | Marqueur simulé |
|---|---:|---:|---:|
| Jaune | 8766 | 8765 | 6 |
| Bleu | 8767 | 8768 | 1 |

Le mode graphique [symétrique](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/docs/dual-team-sensor-symmetry.md) donne trois caméras propres à chaque équipe. Le repère bleu correspond à une rotation de 180° de la table. Les caméras centrales restent sur le même bord du terrain. Charger leur calibration individuelle. Godot fait avancer les deux robots dans [un ordre fixe, jaune puis bleu](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/arena.gd#L1838-L1849). Un avantage lors de contacts simultanés reste une hypothèse. Échanger les couleurs à graine identique permet de le rechercher sans le présupposer.

Le [score actuel](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/autonomy/scoring.py#L27-L62) compte les pierres dans les zones, des bonus de mur et le retour. Le Graal, les PAMI, le bombardement et certaines constructions ne sont pas évalués. Le résultat est partiel, malgré des pages de documentation qui indiquent encore une absence de score. Pour comparer les stratégies, relever aussi le nombre de pierres déposées et le temps de la première dépose. Rejouer chaque paire des deux côtés avec plusieurs graines. Compter séparément les échecs techniques. Pour juger la navigation seule, comparer sur un parcours imposé l’erreur de pose, les collisions, les pertes de mesures et le temps simulé.

## 6. Périmètre de vérification

- **Godot** — 52 réussites sur 57 au premier passage. Le test LiDAR a dépassé 60 s réelles puis a réussi isolément avec 1 000 scans en 100 s simulées. Trois essais graphiques n’ont pas pu démarrer faute d’affichage. La poussée Mecanum a échoué de façon reproductible dans le test d’origine. La variante isolée est documentée plus haut.
- **Python** — 130 tests découverts, 93 réussis et 37 ignorés selon leurs conditions d’exécution. Le test d’intégration optionnel de démarrage à deux a été exécuté séparément, diagnostiqué et rejoué après correction.
- **Dynamique** — 13 scénarios × 3 profils × 180 pas. En répétant le profil stress, les 2 340 lignes concordent pour les poses, vitesses de roues, facteurs de surface, ticks et vecteurs IMU comparés. Les horloges murales et identifiants sont exclus. Cette répétition ne garantit pas la reproductibilité de deux processus de contrôle temps réel.
- **Pilote externe** — essai sur le bleu face au jaune immobile, puis même pilote des deux côtés en mode sans rendu. Le pilote lit les mesures par le SDK, estime au repos le biais du gyroscope et ne consulte aucune pose exacte. Il suppose une IMU alignée. Il ne traite pas les images, ne fait pas d’évitement et ne manipule aucune pierre. Lors des deux matchs de 100 s simulées, le score partiel a été de 10–10 grâce au retour seul. Au premier essai, le bleu a terminé sa séquence à 9,13 s, avec une estimation finale de −3,3 mm en X et −0,1 mm en Y. Aucun relevé indépendant de la pose finale ne permet d’attribuer cette précision au déplacement réel.
- **Limites** — aucun essai sur matériel réel, aucune homologation, aucune validation graphique de la stratégie de référence. Les tests de géométrie des caméras ont pu être exécutés sans rendu. Les propositions de correction ont été vérifiées sur les essais concernés, sans réexécution intégrale de la suite après modification.

## 7. Mesures à effectuer sur le prototype

1. **Chaîne encodeur–roue.** Lever le châssis, commander chaque roue séparément dans les deux sens et vérifier les signes, le nombre de ticks par tour de sortie et les conversions du firmware. Répéter en charge avec une distance externe connue.
2. **IMU.** Enregistrer plusieurs démarrages à froid et à chaud, 60 s immobile par séquence, moteurs coupés puis actifs. Mesurer biais Z, dispersion, dérive, écrêtage et intervalles réels. Ajouter des séquences plus longues pour caractériser la dérive lente. Relever position et orientation de montage.
3. **Traction et freinage.** Répéter à consigne identique sur le tapis les trajets avant, latéraux et diagonaux, les rotations et les arrêts, avec et sans charge. Horodater commande, réponse moteur, IMU, codeurs et pose externe. Utiliser une caméra sur mât calibrée et synchronisée, puis mesurer son incertitude sur une cible fixe avant d’en faire une référence.
4. **Validation indépendante.** Ajuster les paramètres sur une partie des trajets et réserver les autres à la validation. Comparer les erreurs au même instant, le délai de disponibilité, l’erreur maximale et le retour final. Ne retenir un profil comme représentatif qu’après confrontation à ces mesures.

## 8. Reproduire les observations

Depuis la racine d’une copie de travail de `e56cbcf`, sous Linux avec Godot 4 et les dépendances Python de `requirements.txt`. Les commandes sont indépendantes. Les tests qui mettent en évidence les anomalies peuvent retourner un code d’échec sur cette révision. Le banc de dynamique réutilise les fichiers `/tmp/wheel-scenarios-*.json`.

```bash
godot --headless --path . --editor --import --quit
python3 -m unittest discover -s tests/python -v
python3 tests/run_godot_regressions.py
```

### Reprise d’adhérence et synchronisation des mesures

```bash
for profile in ideal nominal stress; do
  WHEEL_PROFILE="$profile" godot --headless --path . --fixed-fps 120 \
    --script res://validation/dynamics_scenarios.gd -- --sensor-foundations --evaluation \
    --dynamics-profile="$profile" --command-port=18770 --stream-port=18769
done
python3 validation/check_dynamics.py
```

L’assertion [sur la reprise d’adhérence](https://github.com/KRAF-T/the-matrix/blob/e56cbcf031683b899400c4bc3895aaa8635340bb/validation/check_dynamics.py#L31) attend 0,35 sur les quatre roues au pas 30 puis 1 en fin d’essai. Pour recalculer la colonne synchrone, reprendre l’intégration des ticks de `validation/analyze_dynamics.py` en ignorant les doublons de séquence. Comparer le résultat à la ligne du même scénario dont le temps égale `encoder.metadata.acquisition_time_s` du dernier échantillon livré, à la microseconde près. Pour la colonne de fin, conserver la dernière pose de la scène. Avec le profil idéal, les deux temps coïncident.

### Poussée latérale et démarrage à deux

```bash
godot --headless --path . --fixed-fps 120 --script res://tests/mecanum.gd -- --physics
RUN_GODOT_INTEGRATION=1 python3 -m unittest discover -s tests/python \
  -p test_match_starter_integration.py -v
```

Pour isoler l’origine de l’échec du démarrage, augmenter d’abord le délai de communication du test seul. Le journal de l’exemple indique alors les deux caméras manquantes. Vérifier séparément les caméras en mode graphique.

### Gabarit des deux châssis

Sur `e56cbcf`, utiliser `tests/fixtures/configuration.json`. Sur `bb14889`, utiliser `examples/configs/revd.json`. Enregistrer cette sonde temporaire hors du dépôt sous `/tmp/sonde_gabarit.gd` puis lancer la commande correspondant à la révision.

```gdscript
extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	var yellow = arena.robot.get_child(0) as CollisionShape3D
	var blue = arena.other_robot.get_child(0) as CollisionShape3D
	print("config=", arena.chassis_dimensions, " yellow=", yellow.shape.size, " blue=", blue.shape.size)
	var ok = yellow.shape.size.is_equal_approx(arena.chassis_dimensions) and blue.shape.size.is_equal_approx(arena.chassis_dimensions) and yellow.position.is_equal_approx(blue.position)
	quit(0 if ok else 1)
```

```bash
# e56cbcf
godot --headless --path . --script /tmp/sonde_gabarit.gd -- --sensor-foundations \
  --dual-robot --clean --sensor-config=res://tests/fixtures/configuration.json
# bb14889
godot --headless --path . --script /tmp/sonde_gabarit.gd -- --sensor-foundations \
  --dual-robot --clean --sensor-config=res://examples/configs/revd.json
```

La sonde suppose que la première forme de collision de chaque robot se trouve à l’indice 0, comme dans les deux révisions testées. Un code de sortie 1 indique une différence de dimensions ou de centrage. Le résultat attendu après correction est 0.

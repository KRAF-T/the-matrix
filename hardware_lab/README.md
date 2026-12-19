# Laboratoire matériel — premier incrément

`directional_sensor.gd` est un prototype autonome de télémètre à rayon unique. Il interroge le moteur physique, sans lire les positions des objets. Le premier objet intercepté occulte les suivants. Il est utilisé par le banc autonome ci-dessous ; ce n'est pas un modèle validé du TF-Luna.

Le montage est un `Transform3D` dans le repère du robot : mètres, axe local −Z vers l'avant. Les paramètres incluent identifiant, équipe, montage, portées, fréquence, latence, écart type du bruit gaussien, masque de collision et graine. Les RID du robot doivent être fournis à `update` pour éviter l'auto-occlusion. Les objets non présents dans le masque de collision sont invisibles. Aucun champ de mesure ou effet de réflectivité n'est encore simulé.

Appeler `update` dans le tick physique, avec le temps de simulation monotone et le `PhysicsDirectSpaceState3D`, puis `poll` avec ce même temps. La cadence est limitée aux ticks appelants et ne génère pas d'échantillons intermédiaires. Le retour contient l'heure d'acquisition, l'heure de disponibilité, l'identifiant, l'équipe, le repère et une distance en mètres ou `null`. Les statuts sont `valid`, `no_return` et `below_min_range`. La latence ne change pas la géométrie à l'acquisition. Les sorties ne contiennent ni identité ni position de l'objet touché.

Test court :

```sh
godot --headless --log-file /tmp/cdr-hardware-lab.log --path . --script res://hardware_lab/sensor_smoke.gd
```

Ce test vérifie deux obstacles physiques, l'occultation, l'exclusion, la cadence, la latence et les deux types de retour absent. Le flux de capteurs du match, le champ conique, la visualisation et la comparaison en boucle fermée restent à faire. Le bruit, la cadence et la portée ne constituent pas une calibration matérielle.

## Banc autonome et SDK

Démarrer le service dans un terminal :

```sh
godot --headless --log-file /tmp/cdr-lab-server.log --path . --script res://hardware_lab/lab_server.gd
```

Dans un autre terminal, exécuter `python3 hardware_lab/benchmark_range.py`. Le service écoute uniquement sur 127.0.0.1:29991 et accepte un client à la fois. `match_sdk.LabRobot` donne accès à `configuration`, `range_samples()`, `advance(distance_m)` et `reset()`. Les mesures sont consommées à la lecture ; la file conserve au plus 128 échantillons, les numéros de séquence permettant de repérer des pertes. Le temps est celui de la simulation. Une mesure déjà acquise peut arriver après un déplacement, à cause de la latence.

Le banc place un obstacle fixe aux dimensions d'une pierre et une paroi derrière. La commande `advance` téléporte le repère du capteur par pas d'au plus 10 cm : aucune dynamique ni collision du robot n'est simulée. La géométrie est celle des collisions physiques, et le contrôleur ne reçoit pas les positions des objets. Ce banc ne permet pas encore de tester la prise, le transport ou les stratégies de match ; il n'est pas connecté au flux `MatchRobot.measurements()`.

Le benchmark vérifie sept distances de 0,945 à 0,345 m après six pas de 10 cm ; il compare les mesures à la géométrie connue seulement côté évaluation. Il s'agit d'un contrôle fonctionnel idéal, pas d'une estimation des performances du TF-Luna.

## Carte de profondeur expérimentale

Le banc expose aussi `front_tof` par `LabRobot.depth_frames()`. Chaque `DepthFrame` contient dimensions, distances et statuts en ordre de lecture (de haut en bas, puis de gauche à droite), en mètres, dans le repère du capteur. `null` indique une zone sans distance exploitable ; les statuts précisent la cause. Les rayons sont échantillonnés au centre des cellules d'une projection rectiligne et les distances sont mesurées le long des rayons. Le modèle permet de changer résolution, champ horizontal et vertical, montage, cadence, portée, bruit, latence et masque dans sa configuration GDScript. Le service utilise ici 4 × 4 zones et 45° × 45° ; ces valeurs sont des hypothèses de banc et non une calibration VL53L8CX. Il ne modélise ni l'intégration optique sur une zone, ni les retours multiples, ni les effets des matériaux ou de la lumière. Une zone ne correspond donc pas à un seul rayon réel.

Après démarrage du service, lancer `python3 hardware_lab/benchmark_tof.py`. Dans la scène testée, les rayons centraux de la grille passent au-dessus et au-dessous de la pierre à la position initiale et atteignent la paroi ; après une avance de 0,6 m, huit rayons touchent la pierre. Ce résultat porte uniquement sur cette discrétisation et ce montage, pas sur la détection réelle par un module multizone.

## Sondes de manipulation préliminaires

- `godot --headless --log-file /tmp/cdr-gripper-probe.log --path . --script res://hardware_lab/gripper_probe.gd` appelle directement `try_grasp` de la pince existante avec sept décalages latéraux. Les prises réussissent à −2, 0 et +2 mm, et échouent à ±4 et ±10 mm. Cet essai caractérise le critère de sélection actuel ; il ne teste ni fermeture physique ni récupération d'une prise imparfaite.
- `godot --headless --log-file /tmp/cdr-stack-probe.log --path . --script res://hardware_lab/stack_probe.gd` déplace une pierre inférieure cinématique tandis qu'une pierre supérieure reste un corps physique libre. Pour les coefficients de friction 0,3 et 0,6 et les accélérations 0,5 et 2 m/s², aucune chute n'a été observée sur quatre essais à 60 Hz. Les déplacements relatifs en fin d'essai sont proches de −4 mm et −17 mm respectivement ; ils sont sensibles à la discrétisation et à la synchronisation du support. La masse de 0,1 kg et les frottements sont hypothétiques. Il n'y a ni pince, ni rotation, ni décélération, ni répétitions : cet essai ne valide pas le transport d'une pile.

Ces sondes sont des points de départ, pas les deux variantes de manipulation complètes demandées. Il reste à représenter les mécanismes de centrage et de transport, instrumenter les collisions et pertes, et comparer les variantes à la référence dans des scénarios complets et des matchs multi-graines.

## Essai de guides passifs inclinés

`godot --headless --log-file /tmp/cdr-funnel.log --path . --script res://hardware_lab/funnel_probe.gd` compare un sol plat témoin à deux guides fixes formant un entonnoir. Une pierre rigide de 100 g, friction 0,3, est lâchée à 340 mm au-dessus du sol. Les guides produisent le centrage par contact pendant la chute, sans élargir le critère de saisie du code existant. Dix essais déterministes sont exécutés à 60 Hz, sans perturbation aléatoire : un par décalage et variante.

| Décalage initial | Sans guide : position finale | Avec guides : position finale |
|---:|---:|---:|
| −30 mm | −30,0 mm | +4,0 mm |
| −15 mm | −15,0 mm | −0,25 mm |
| 0 mm | 0 mm | 0 mm |
| +15 mm | +15,0 mm | +0,31 mm |
| +30 mm | +30,0 mm | −4,0 mm |

Résultats bruts : [`results/funnel-run.txt`](results/funnel-run.txt). Exécution avec Godot 4.7.1, commit de base `6bf140cb7d4a6f1b1b6d0a1ed4d2a51bc052dd5b` et fichiers du laboratoire non commités. SHA-256 du script exécuté : `87b187cff8f5f4cc9e8f840d6e6ec21ca53de8e823992a28e20c50d6a54c2b45`. L'essai appelle ensuite `try_grasp` de la pince existante : 3 cas sur 5 sont admissibles avec guides, contre 1 sur 5 sans guides. Les deux cas à ±30 mm restent non admissibles. L'appel direct ne teste ni fermeture des mors ni transfert depuis l'entonnoir : ce n'est pas une prise complète.

**Limites** : il s'agit d'une pierre lâchée dans un entonnoir fixe, non d'une pince embarquée approchant une pierre au sol. Le dispositif nécessite un transfert vertical, l'encombrement et la compatibilité réglementaire n'ont pas été vérifiés, et la hauteur de chute, le frottement, la déformation et le temps de transfert ne sont pas calibrés. Il faut relier les guides à une séquence de prise, tester orientation et perturbations, puis mesurer les frottements et la déformation sur carton réel avant de conclure.

## Contact binaire et rotation de pile

`front_contact` est disponible via `LabRobot.contact_samples()`. Un volume placé à l'avant du banc déclenche un booléen lorsqu'il chevauche une forme physique ; il n'identifie pas l'objet et ne mesure aucune force. Le volume, le masque, la cadence et la latence sont paramétrables dans `contact_sensor.gd`. Il n'est pas encore monté sur les mors animés de la pince. Vérifications : `godot --headless --log-file /tmp/cdr-contact.log --path . --script res://hardware_lab/contact_smoke.gd` puis, service lancé, `python3 hardware_lab/benchmark_contact.py`.

`stack_rotation_probe.gd` fait tourner une pierre inférieure cinématique avec une pierre supérieure libre initialement décalée de 25 mm. Sur six essais (frictions hypothétiques 0,3 et 0,6 ; 0, 0,6 et 1,2 rad/s), aucune chute n'est observée pendant 1,5 s. Le déplacement relatif maximum enregistré est inférieur à 0,8 mm dans ces conditions. Résultats bruts : [`results/stack-rotation-run.txt`](results/stack-rotation-run.txt) ; SHA-256 du script : `9616ac4d44bd18e96c232a36e7c5d0ecad0513781f58e4abbc074d817a07620e`. L'essai de translation est enregistré dans [`results/stack-translation-run.txt`](results/stack-translation-run.txt) ; SHA-256 du script : `cb610d8fb70932d4367904a649f247f4cccadac44daf363ffe4d4daffb43f171`. Base `6bf140cb7d4a6f1b1b6d0a1ed4d2a51bc052dd5b`, Godot 4.7.1, scripts non commités.

Ces essais de pile ne modélisent pas les forces de serrage ni une commande réelle du robot ; une seule répétition est réalisée par condition et les trajectoires ne couvrent pas les chocs ou la dépose. Le déplacement cinématique peut produire des artefacts de solveur. Ils ne constituent pas une validation du transport physique ni une comparaison de score en match.

## Visualisation du banc

Pour ouvrir la scène avec une fenêtre, lancer `godot --log-file /tmp/cdr-lab-server.log --path . --script res://hardware_lab/lab_server.gd`. Les flèches déplacent le rig à 0,15 m/s ; le client SDK peut aussi le déplacer. La translation est cinématique, sans collisions du châssis. Le volume jaune représente le rig, la pierre et la paroi sont les mêmes formes physiques que celles interrogées par les capteurs. Le rayon rouge représente le télémètre, les rayons cyan les zones ToF avec retour et les gris les zones sans retour. La valeur de contact est affichée dans le panneau. La visualisation utilise les dernières mesures disponibles, retardées, mais dessine les faisceaux depuis le montage actuel : lors d'un mouvement elles ne reconstituent pas la pose à l'acquisition. Ces diagnostics ne sont pas transmis comme positions d'objets au SDK.

L'essai `godot --headless --log-file /tmp/cdr-low-obstacle.log --path . --script res://hardware_lab/low_obstacle_probe.gd` vérifie un obstacle de 150 mm : le rayon physique bas mesure 0,95 m, tandis qu'un rayon du modèle LiDAR rotatif existant à 390 mm ne retourne rien. Le test porte sur un seul angle et une géométrie idéale ; il ne valide pas l'évitement. La [bibliographie commentée](industrial_references.md) décrit les principes utilisés et leurs limites.

La capture graphique du banc est disponible dans [`results/lab-sensors.png`](results/lab-sensors.png). Elle peut être reproduite par `godot --log-file /tmp/cdr-lab-visual.log --path . --script res://hardware_lab/lab_server.gd -- --capture-lab=hardware_lab/results/lab-sensors.png` avec un affichage graphique disponible.

## Essais des variantes sur la pince existante

`guided_approach_probe.gd` compare la pince témoin à `guided_gripper.gd`, qui ajoute deux guides à collision physique au châssis. La routine de poussée de `arena.gd` est utilisée à 0,1 m/s ; le critère de `try_grasp` n'est pas modifié. Aux décalages de −10, 0 et +10 mm, les deux variantes ne sélectionnent que le cas centré. Les guides n'ont donc pas montré de gain dans ces conditions et ne doivent pas être considérés comme une amélioration validée. Traces : [`results/guided-approach-run.txt`](results/guided-approach-run.txt). Les guides augmentent l'encombrement et n'ont pas fait l'objet d'une vérification réglementaire.

`stack_gripper.gd` est une variante expérimentale pour lever la pierre inférieure. Lors d'un levage uniquement, elle autorise un contact déjà présent avec un corps rigide libre au-dessus de la pierre tenue ; aucune pierre supérieure n'est attachée. `stack_existing_gripper_probe.gd` compare les deux pinces : le témoin bloque la levée, la variante lève de 10 mm et parcourt 100 mm avec la pierre supérieure libre dans un essai court. Traces : [`results/stack-gripper-comparison.txt`](results/stack-gripper-comparison.txt). Ce résultat n'établit pas le comportement dans les virages, au freinage, à la dépose ou avec une pile complète ; la pince ne modélise pas les efforts de serrage et l'extension de contact de 6 mm est une tolérance numérique, non une mesure mécanique. Les deux variantes restent expérimentales.

Reproduction :

```sh
godot --headless --log-file /tmp/cdr-guided-probe.log --path . --script res://hardware_lab/guided_approach_probe.gd
godot --headless --log-file /tmp/cdr-stack-gripper.log --path . --script res://hardware_lab/stack_existing_gripper_probe.gd
```

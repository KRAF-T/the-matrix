# Laboratoire matériel — premier incrément

> **Intégration (SIMULATOR-CONSOLIDATION-001)** : provenance, options, limites et commandes de reproduction dans
> [INTEGRATION.md](INTEGRATION.md). Sept rapports cités plus bas (`rapport-comparatif.md`, `closed-loop-report.md`,
> `rendered-*/rapport.md`, `dual-active-evaluated/rapport.md`) sont introuvables : voir la section « Rapports
> introuvables » d’INTEGRATION.md.

`directional_sensor.gd` est un prototype autonome de télémètre à rayon unique. Il interroge le moteur physique, sans lire les positions des objets. Le premier objet intercepté occulte les suivants. Il est utilisé par le banc autonome ci-dessous ; ce n'est pas un modèle validé du TF-Luna.

Le montage est un `Transform3D` dans le repère du robot : mètres, axe local −Z vers l'avant. Les paramètres incluent identifiant, équipe, montage, portées, fréquence, latence, écart type du bruit gaussien, masque de collision et graine. Les RID du robot doivent être fournis à `update` pour éviter l'auto-occlusion. Les objets non présents dans le masque de collision sont invisibles. Aucun champ de mesure ou effet de réflectivité n'est encore simulé.

Appeler `update` dans le tick physique, avec le temps de simulation monotone et le `PhysicsDirectSpaceState3D`, puis `poll` avec ce même temps. La cadence est limitée aux ticks appelants et ne génère pas d'échantillons intermédiaires. Le retour contient l'heure d'acquisition, l'heure de disponibilité, l'identifiant, l'équipe, le repère et une distance en mètres ou `null`. Les statuts sont `valid`, `no_return` et `below_min_range`. La latence ne change pas la géométrie à l'acquisition. Les sorties ne contiennent ni identité ni position de l'objet touché.

Test court :

```sh
godot --headless --log-file /tmp/cdr-hardware-lab.log --path . --script res://hardware_lab/sensor_smoke.gd
```

Ce test vérifie deux obstacles physiques, l'occultation, l'exclusion, la cadence, la latence et les deux types de retour absent. Un modèle de champ conique et la comparaison des approches en boucle fermée restent à faire. Le bruit, la cadence et la portée ne constituent pas une calibration matérielle.

## Banc autonome et SDK

Démarrer le service dans un terminal :

```sh
godot --headless --log-file /tmp/cdr-lab-server.log --path . --script res://hardware_lab/lab_server.gd
```

Dans un autre terminal, exécuter `python3 hardware_lab/benchmark_range.py`. Le service écoute uniquement sur 127.0.0.1:29991 et accepte un client à la fois. `match_sdk.LabRobot` donne accès à `configuration`, `range_samples()`, `advance(distance_m)` et `reset()`. Les mesures sont consommées à la lecture ; la file conserve au plus 128 échantillons, les numéros de séquence permettant de repérer des pertes. Le temps est celui de la simulation. Une mesure déjà acquise peut arriver après un déplacement, à cause de la latence.

Le banc place un obstacle fixe aux dimensions d'une pierre et une paroi derrière. La commande `advance` téléporte le repère du capteur par pas d'au plus 10 cm : aucune dynamique ni collision du robot n'est simulée. La géométrie est celle des collisions physiques, et le contrôleur ne reçoit pas les positions des objets. Ce banc ne permet pas de tester la prise, le transport ou les stratégies de match. Une acquisition expérimentale séparée est disponible en match comme décrit plus bas ; elle n'est pas intégrée au flux `MatchRobot.measurements()`.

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

`stack_gripper.gd` est une variante expérimentale pour lever la pierre inférieure. Lors d'un levage uniquement, elle autorise un contact déjà présent avec un corps rigide libre au-dessus de la pierre tenue ; aucune pierre supérieure n'est attachée. `stack_existing_gripper_probe.gd` compare les deux pinces : le témoin bloque la levée, la variante lève de 10 mm et parcourt 100 mm avec la pierre supérieure libre dans un essai court. Traces : [`results/stack-gripper-comparison.txt`](results/stack-gripper-comparison.txt). Ce résultat n'établit pas la stabilité dans les virages, au freinage ou à la dépose ; la pince ne modélise pas les efforts de serrage et l'extension de contact de 6 mm est une tolérance numérique, non une mesure mécanique. Les deux variantes restent expérimentales.

Reproduction :

```sh
godot --headless --log-file /tmp/cdr-guided-probe.log --path . --script res://hardware_lab/guided_approach_probe.gd
godot --headless --log-file /tmp/cdr-stack-gripper.log --path . --script res://hardware_lab/stack_existing_gripper_probe.gd
```

## Utilisation des variantes dans le match

Les options `--experimental-guided-gripper` et `--experimental-stack-gripper` sélectionnent respectivement les guides ou le levage de pile, pour les robots construits par la scène. Sans option, la pince témoin est conservée. Ne pas combiner les deux options : la première a priorité. La commande SDK `lift_stack` n'est acceptée que pour la pince de pile lorsqu'une pierre est tenue au niveau 1 ; elle commande une hauteur de 65 mm. Les hypothèses de sélection de la pierre et la tenue cinématique héritées de la pince restent idéalisées.

Pour reproduire une série avec l'environnement Python du projet et Godot graphique :

```sh
.venv/bin/python hardware_lab/match_baseline.py --out runs/essai-pile --config hardware_lab/configs/stack_clear_match.json --seeds 1 2 3
```

Le dossier de sortie doit être nouveau. Les ports locaux doivent être libres ; une erreur de lancement ne compte pas comme un score nul. Le rapport comparatif (`results/rapport-comparatif.md`) réunissait résultats, vidéos, méthodes et limites *(rapport historique introuvable : conclusion non vérifiée, voir [INTEGRATION.md](INTEGRATION.md#rapports-introuvables))*. Le nombre de ticks de collision instrumentés concerne seulement les requêtes de déplacement et ne compte pas tous les contacts.

## Capteurs expérimentaux dans un match

L'option `--experimental-range-sensors` active un banc de capteurs par robot dans le match. `MatchRobot.configuration['experimental_hardware_sensors']` décrit uniquement les capteurs de son équipe ; `MatchRobot.experimental_hardware_samples()` consomme leur file indépendante (128 échantillons maximum, perte des plus anciens si le programme tarde). Chaque mesure porte identifiant, équipe, séquence, heure d'acquisition et heure de disponibilité en secondes de simulation, repère et statut ; le SDK vérifie aussi l'identité de session et d'équipe de la réponse. La file n'est pas intégrée à `measurements()`, à `SensorCache` ou aux enregistrements/relectures existants. Un appel lorsque l'option est absente renvoie une erreur.

Les paramètres sont facultatifs dans `simulation.experimental_hardware`, séparés par équipe, puis par identifiant `front_range`, `front_tof`, `front_contact`. Exemple :

```json
{
  "simulation": {
    "experimental_hardware": {
      "yellow": {
        "front_range": {"position_m": [0, 0.07, 0], "rpy_rad": [0, 0, 0], "frequency_hz": 5, "latency_s": 0.1, "noise_stddev_m": 0.01},
        "front_tof": {"rows": 2, "columns": 3, "horizontal_fov_deg": 45, "vertical_fov_deg": 45}
      },
      "blue": {"front_tof": {"enabled": false}}
    }
  }
}
```

Ajouter cette section à une configuration de capteurs complète, puis lancer Godot avec `--sensor-config=... --experimental-range-sensors`. Positions en mètres et rotations Euler XYZ en radians dans le repère Godot du robot ; axe de visée local −Z. Portée minimale et maximale, cadence, latence, bruit gaussien, masque de collision et graine sont réglables pour les télémètres ; taille, cadence, latence et masque le sont pour le contact. Un masque ou une géométrie occultante agit sur les requêtes physiques ; le bruit de contact et la divergence optique ne sont pas modélisés. Le contact est fixé au repère du châssis, non aux mors mobiles.

Vérification de bout en bout avec deux équipes et configurations distinctes : `.venv/bin/python hardware_lab/check_match_sensors.py` (Godot et ports locaux libres requis). L'essai vérifie le contenu et l'isolement des réponses, pas les performances physiques.

## Comparaison courte en boucle fermée

> Les rapports de cette section et des comparaisons rendues ci-dessous sont introuvables (voir [INTEGRATION.md](INTEGRATION.md#rapports-introuvables)). Les descriptions sont conservées pour mémoire ; leurs conclusions ne sont pas vérifiées.

La comparaison géométrique des capteurs (`results/closed-loop-report.md`, introuvable) utilise les collisions physiques et des observations seulement, sur cinq graines. Elle est distincte du contrôle de match : la caméra y est une silhouette par rayons, l'odométrie est un modèle 1D et l'IMU, les images réelles et les collisions du châssis ne sont pas modélisées.

La comparaison avec caméra effectivement rendue (`results/rendered-camera/rapport.md`, introuvable) complète la sonde géométrique : elle utilise un marqueur blanc simplifié et non le détecteur ArUco de match. Ses limites et les 20 résultats individuels étaient documentés dans ce rapport.

## Série à deux robots actifs

Le lanceur suivant joue chaque graine dans les deux affectations de couleur : la stratégie de pile et sa pince expérimentale contre la stratégie témoin et sa pince d'origine. Les deux profils changent les hypothèses provisoires de traction, de dynamique, d'encodeurs et d'IMU ; ils ne changent pas le frottement carton/carton. Chaque match dure 100 s de simulation, donc la série complète peut demander plus d'une demi-heure.

```sh
.venv/bin/python hardware_lab/dual_series.py --out runs/serie-active --seeds 1 2 3 4 5 --profiles nominal stress
python3 hardware_lab/summarize_dual_series.py runs/serie-active
```

La sortie comprend les configurations, le patch des fichiers suivis, des copies et empreintes des sources expérimentales, les journaux des deux contrôleurs et les scores partiels. Le résumé ne transforme jamais un échec ou un match absent en zéro. Les « ticks de collision » proviennent des requêtes de déplacement et ne dénombrent ni contacts distincts ni tous les chocs ; ils sont disponibles seulement côté évaluation, pas dans les contrôleurs. La commande de lancement accepte `--resume` si les sources, les graines et les profils correspondent exactement au manifeste initial ; une tentative interrompue est conservée et reprise dans un autre dossier. Les lignes déjà enregistrées, y compris les échecs, ne sont pas relancées automatiquement.

La comparaison avec petit angle initial et gyroscope simulé (`results/rendered-imu/rapport.md`, introuvable) ajoute une correction d'orientation à la caméra rendue. Elle reste un banc cinématique et ne remplace pas un essai d'odométrie Mecanum et d'IMU en match.

La comparaison avec châssis physique (`results/rendered-physical/rapport.md`, introuvable) ajoute les collisions en translation au banc caméra/IMU. Elle documente une anomalie : immobilisation et proximité de la pierre sans retour de collision `move_and_collide` dans certains essais.

La comparaison avec Mecanum, quatre encodeurs et IMU (`results/rendered-mecanum/rapport.md`, introuvable) couvre cinq graines et les profils nominal et stressé. Le seuil de réussite y est radial et ne constitue pas un essai de prise.

### Guidage final en match (expérimental)

Les configurations `range_stack_match.json` et `tof_stack_match.json` choisissent respectivement le télémètre directionnel et les quatre zones centrales du ToF. La stratégie active le capteur uniquement après l'alignement visuel et conserve la supervision existante. Deux échantillons distincts, récents et cohérents sont nécessaires ; les mesures invalides, incohérentes avec la cible visuelle et les capteurs non configurés provoquent un arrêt, puis un échec après une seconde. La commande est limitée à 40 mm/s et la distance de prise utilise la géométrie provisoire d'une demi-pierre de 55 mm. Les mesures ToF centrales sont projetées sur l'axe avant ; elles ne fournissent pas d'identité de cible. Un objet proche peut donc être confondu avec la pierre même après validation géométrique. Cette logique ne constitue pas un dispositif de sécurité matériel.

La comparaison en match utilise `hardware_lab/range_series.py` : télémètre monté sur l'avant du châssis à `[0, 0.055, -0.15]` dans les coordonnées Godot, deux robots autonomes et pinces pile des deux côtés. Exemple :

```sh
.venv/bin/python hardware_lab/range_series.py --out hardware_lab/results/essai --seeds 6 7 8 --profiles nominal stress --variant range
```

Chaque série conserve ses sources, son manifeste, ses journaux et les scores partiels ; `report_range_series.py DOSSIER` génère un rapport. `resume_series.py DOSSIER` conserve les essais interrompus séparément et reprend les cas manquants. Les séries emploient des serveurs locaux et une fenêtre Godot graphique et prennent au moins 100 secondes par match. La configuration `range_beacon_match.json` active en outre le recalage existant par caméra centrale ; cette activation est une hypothèse expérimentale, pas une preuve d'amélioration sous stress. Les séries et résolutions utilisées doivent être vérifiées dans leurs manifestes respectifs.

Pour le recalage sous stress, `range_beacon_dual_match.json` active les caméras centrale et latérale à 1280 × 720, 5 Hz (`range_beacon_dual_sensors.json`). L’estimateur conserve ses contrôles d’innovation ; les journaux distinguent détections, rejets de balise et corrections effectivement acceptées. Dans les six matchs de validation, une prise a été confirmée mais la pile est arrivée hors de la zone prévue : il s’agit d’une piste expérimentale et non d’un réglage validé pour le match. Voir `results/rapport-deux-cameras-stress.md`. Les configurations et sources exactes utilisées pour les séries sont archivées dans leurs manifestes, avant l’ajout des fichiers de lancement autonomes.


## Contact des cartons et masse du robot

Le contact utilise une masse robot configurable (6 kg par défaut) et une force maximale configurable (12 N par défaut), toutes deux provisoires. Le robot reste cinématique : le transfert d'impulsion ne simule pas intégralement son recul. Les cartons restent libres sauf celui tenu par la pince expérimentale. Le détail des hypothèses et des résultats figure dans [le rapport](v2_results/rapport-masse-contact-001.md).

Après un nouveau clonage, importer les ressources une première fois avec `godot --headless --editor --path . --quit`. Les essais de contact se lancent ensuite sans rendu graphique :

```sh
.venv/bin/python hardware_lab/run_carton_push_checks.py --out /tmp/essai-poussee-carton
.venv/bin/python hardware_lab/run_carton_push_matrix.py --out /tmp/matrice-poussee-carton
```

`hardware_lab/godot_jolt.py` lance Jolt via une configuration temporaire, sans modifier `project.godot`. Le canal de vérité terrain est réservé au superviseur et activé seulement avec `--evaluation --evaluation-carton-trace`.

Pour reproduire un match autonome avec une nouvelle graine, sans chemins propres à une machine :

```sh
.venv/bin/python hardware_lab/run_carton_match.py --out /tmp/match-carton --profile nominal --seed 6
```

Le dossier de sortie ne doit pas déjà exister. Ajouter `--realtime` pour éviter l'accélération du temps simulé. Le résultat peut échouer à l'acquisition ; les journaux sont conservés pour analyse.

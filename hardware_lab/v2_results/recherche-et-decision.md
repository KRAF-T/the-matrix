# Recherche industrielle et matrice de décision — laboratoire V2

État : hypothèses à examiner, pas de validation physique ni d’homologation. Les performances et cotes du robot sont celles des configurations de simulation, sauf indication contraire. Les essais historiques de `hardware-lab-main` restent séparés de la base fusionnée ; voir [inventaire](inventaire.md).

## Points techniques vérifiés

- **TF-Luna** : le [manuel Benewake](https://en.benewake.com/uploadfiles/2025/04/20250430174515390.pdf) spécifie une plage de 0,2 à 8 m dans des conditions de cible données, un champ théorique de 2°, une résolution de 1 cm et une précision de ±6 cm de 0,2 à 3 m. L’ancien capteur directionnel simulé acceptait 2 cm et servait à arrêter à environ 4,5 cm de la face : ces essais ne représentent pas un TF-Luna réel. Un TF-Luna pourrait être étudié plus en amont ou pour la navigation, avec vérification de la cible, de l’éclairage et de l’angle ; il ne valide pas seul une approche finale millimétrique.
- **VL53L8CX** : la [fiche ST](https://www.st.com/resource/en/datasheet/vl53l8cx.pdf) indique 2–400 cm par zone et un champ nominal de 45° × 45° ; le [manuel ST](https://www.st.com/content/st_com/en/technical-documents/UM3109.html) indique au maximum 60 Hz en 4 × 4 et 15 Hz en 8 × 8. La portée dépend de la cible et de la lumière. Le banc historique utilise un rayon géométrique par zone : il ne simule ni histogrammes, ni surfaces mixtes, ni interférences optiques ni toutes les pertes. Mesurer sur les vrais cartons et le cache optique avant de choisir.
- **Mât** : la [documentation Arducam Hawkeye](https://docs.arducam.com/Raspberry-Pi-Camera/Native-camera/64MP-Hawkeye/) décrit un capteur 64 MP, une mise au point motorisée et un obturateur roulant. La référence V2 demandée est le flux 16 MP, pas une preuve d’une cadence ou d’une latence sur l’ordinateur cible. Mesurer capture, transmission, ROI, détection et recalage bout en bout ; les images doivent provenir du rendu, avec calibration et horodatage.
- **Docking** : [Nav2](https://docs.nav2.org/rolling/tutorials/general_tutorials/using_docking/) sépare approche, détection du dock et vérification de l’état final. Principe transposable : approche rapide vers une pose d’observation, asservissement relatif lent, puis confirmation indépendante de la prise. Ce n’est pas une validation du logiciel Nav2 dans ce robot.
- **Pince adaptative** : le [manuel Robotiq 2F](https://assets.robotiq.com/website-assets/support_documents/document/online/2F-85_2F-140_TM_InstructionManual_HTML5_20190206.zip/2F-85_2F-140_TM_InstructionManual_HTML5/Content/1.%20General_Presentation.htm) décrit des doigts sous-actionnés qui s’adaptent à l’objet. Principe à prototyper à l’échelle Eurobot : mâchoires symétriques guidées, léger débattement et limite d’effort. Le matériel industriel cité n’est pas supposé compatible en masse, course ou enveloppe.
- **Transfert et stockage** : les [modules Interroll](https://www.interroll.com/products/mcp) combinent convoyeurs, transferts et élévateurs. Pour ce robot, un support inférieur escamotable ou un petit transfert à bande peut être évalué avant un magasin complet : il faut comparer l’encombrement, la masse, les temps de cycle et les blocages réels. Le gain d’un stockage supplémentaire n’est pas établi si une pile de trois est transportée de façon fiable.

## Matrice provisoire

| Architecture | Rôle | Intérêt | Risques / coût à mesurer | Priorité d’essai |
|---|---|---|---|---|
| LiDAR rotatif | Navigation et détection d’obstacles | Référence en champ large | Objets sous le plan de balayage, bordures et occultations | Haute : conserver comme témoin |
| TF-Luna | Portée directionnelle en amont | Faisceau étroit, cadence réglable | Zone aveugle < 20 cm, précision à vérifier, champ limité | Moyenne : couverture et distance réelle |
| VL53L8CX | Manipulation et obstacles bas | Zones multiples, 2 cm minimum annoncé | Erreurs par zone, multi-cibles, cache, lumière et cadence 8 × 8 | Haute : mesures sur vrais cartons |
| Caméra embarquée | Cible et alignement relatif | Mesure de direction et identification visuelle | Occlusion près de la pince, netteté et charge de calcul | Haute |
| Caméra de mât | Localisation absolue | Réduit la dérive si balise visible et bien calibrée | Masquage, angle, délai, calibration, traitement 16 MP | Haute : comparer flux et ROI |
| Centrage passif et butées souples | Manipulation | Tolérance mécanique au défaut latéral | Effort sur carton, blocage et déplacement de la pile | Haute : maquette instrumentée |
| Maintien supérieur | Transport | Limite le basculement attendu | Masse, effort sur carton, hauteur et temps d’engagement | Haute : comparer à témoin |
| Support inférieur escamotable | Transport | Réduit la dépendance au frottement de la pince | Insertion, jeu sous pierre, collisions et masse | Haute : maquette |
| Stockage / convoyeur compact | Actions multiples | Peut supprimer des trajets | Masse, volume, complexité et temps de transfert | Différer jusqu’à mesure du cycle pile |

Ces dispositifs de navigation et manipulation ne sont pas assimilés à des dispositifs de sécurité certifiés. Les distances d’arrêt théoriques figurent dans [stopping-envelope](stopping-envelope/README.md) et ne comprennent aucune marge, probabilité de détection ou certification.

## Prototypes physiques et grandeurs à mesurer

1. Mesurer masse et dimensions de chaque pierre, position et dispersion du centre de gravité, rigidité et effort d’écrasement. Mesurer séparément le coefficient de friction mâchoire/carton et carton/carton, statique et dynamique, dans les deux orientations, avec répétitions et état de surface documenté.
2. Sur un banc retenu et protégé, augmenter l’effort par mâchoire avec capteurs d’effort et position, relever le glissement, l’écrasement et l’hystérésis. Comparer pince seule, centrage compliant, maintien supérieur et support inférieur, à masse et vitesse contrôlées. L’[enveloppe analytique](stack-envelope/README.md) propose des plages, pas des consignes d’essai.
3. Avec masses et centre de gravité caractérisés, appliquer des rampes de translation, freinage et rotation ; enregistrer IMU, vidéo, position relative de chaque pierre, vitesse et effort. Marquer tout renversement, désolidarisation, faux maintien et dommage ; arrêter le test au seuil convenu par l’équipe.
4. Sur une zone d’essai délimitée, mesurer toute la chaîne de perception et de freinage pour chaque vitesse et état de sol : obstacle bas, pierre, bordure, petit robot et robot adverse ; inclure angles morts, faux positifs, faux négatifs et temps perdu. Les critères d’homologation doivent être vérifiés séparément auprès des règles et procédures applicables.
5. Mesurer la caméra Hawkeye réelle : calibration intrinsèque/extrinsèque, distance et taille de balise, flou et occultation, résolution complète versus ROI, latence, fréquence, CPU et dérive après glissement. La vérité terrain, issue par exemple d’un système de mesure indépendant, reste réservée à l’évaluation.

Grandeurs encore inconnues : masses réelles, pressions admissibles, raideur et adhérence des cartons, couple et courant disponibles, inerties, répartition de charge, trajectoires freinées réelles, latence de chaque capteur et capacités de calcul sur ordinateur embarqué.

## Autres actions de jeu à qualifier

L’étude existante du dépôt identifie notamment Graal, PAMI et boulets comme actions hors du modèle de score partiel ([scénarios](../../docs/robot-design-exploration-001/05-scenarios-de-match.md)). Pistes de conception à examiner sans présumer leur conformité :

- **Graal** : interface d’accrochage ou fourche dédiée, compatible avec la pince à pierre, et emplacement sécurisé pendant le trajet. Faire une maquette d’interface et chronométrer la transition pierre/Graal ; vérifier l’emprise et l’effort au regard des règles applicables.
- **PAMI** : retenue et déverrouillage mécanique dédiés, avec retour de position du verrou, pour éviter d’occuper la pince ; vérifier déclenchement, enveloppe et calendrier sur l’édition exacte du règlement.
- **Boulets** : module autonome de maintien et transfert commandé, à comparer à la place nécessaire pour les piles ; ne pas supposer que la propulsion ou le score sont déjà simulés.

Les gains de score de ces actions ne sont pas inclus dans les scores partiels des matchs. Établir le cycle complet et l’impact masse/encombrement avant d’ajouter des actionneurs au simulateur.

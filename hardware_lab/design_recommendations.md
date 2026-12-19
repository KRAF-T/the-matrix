# Pistes de prototype — statut exploratoire

Ces propositions ne sont pas une conception mécanique définitive et ne démontrent ni conformité ni sécurité. Dimensions du robot et carton issues des hypothèses du simulateur ; les essais physiques et la validation de l'équipe restent nécessaires.

## A. Pince et détection de prise

```text
 vue de dessus, principe seulement
       guides inclinés
       \   pierre  /
        |=========|       <-- mors et patins
       [   pont   ]
```

La variante `guided_gripper.gd` ajoute deux guides de 160 × 8 × 45 mm, inclinés d'environ 11,7°, au modèle de pince. Ils ajoutent des collisions physiques, sans augmenter la tolérance de sélection de la pince. Dans l'essai de translation simple, ils n'améliorent pas les décalages de ±10 mm : il ne faut pas retenir cette géométrie comme solution validée. Elle peut aussi dépasser le périmètre admissible. L'entonnoir gravitaire séparé recentre mieux à ±15 mm, mais exige une alimentation verticale non intégrée au robot.

Nomenclature indicative pour une maquette, sans choix définitif : deux guides imprimés ou découpés avec patins interchangeables, ressorts ou montage flottant à définir, visserie, deux capteurs de contact ou de présence, acquisition par l'électronique existante. Les capteurs doivent être caractérisés avec le carton ; la présence seule ne garantit pas la tenue. Mesurer l'effort de serrage et l'écrasement, le temps de fermeture, les tolérances latérale et angulaire, les faux contacts et le périmètre avec pierre. Tester au sol une maquette non motorisée avant intégration.

## B. Transport d'une pile par la pierre du bas

```text
       [ pierre libre ]
       [ pierre libre ]    <- guides latéraux éventuels à étudier
  mors [ pierre tenue ] mors
           châssis
```

Le prototype `stack_gripper.gd` conserve les pierres supérieures comme corps rigides libres. Les essais courts ont montré une levée de 10 mm et une translation de 100 mm de piles de deux et trois pierres, sous les hypothèses du simulateur. La charge nominale d'une pile simulée vaut environ 270 g (3 × 90 g). La hauteur nominale avant levée est environ 330 mm ; 10 mm de dégagement la portent à environ 340 mm, hors tolérances, supports et inclinaison. Ces valeurs ne démontrent pas le respect des limites réglementaires.

Nomenclature indicative : pince et élévateur existants, butées et éventuellement guides de retenue amovibles, capteur de position de levage, capteurs de présence aux mors, butée mécanique de course, fixations. Tout guidage supplémentaire doit être conçu et mesuré avant fabrication. Avant un prototype motorisé : mesurer la masse et les dimensions de plusieurs pierres, le coefficient de frottement carton/carton et carton/patins, la force minimale de prise sans écrasement, les accélérations et distances d'arrêt à charge, la tenue en rotation et au freinage, le glissement puis le basculement, et le comportement lors de la dépose. Répéter avec des cartons déformés et des hauteurs variées.

## C. Capteurs

Garder le LiDAR rotatif comme référence et essayer séparément un capteur bas et un télémètre de pince. Le cas `low_obstacle_probe.gd` illustre seulement une différence de hauteur des rayons. Nomenclature indicative : un module de distance directionnel, un module ToF multizone à comparer, supports inclinables, alimentation et adaptation logique conformes aux fiches, protections optiques, câbles et contrôleur compatibles. Mesurer la portée, les zones masquées par la pince ou la charge, les retours du sol, l'éclairage, les matériaux et la latence. Un essai simulé ne garantit pas l'homologation physique.

Les supports, la tenue des câbles, la masse additionnelle, les coûts et les quantités ne sont pas arrêtés ; les définir après essais et vérification de l'enveloppe réelle. Une carte ToF ne remplace pas automatiquement un système complet d'évitement.

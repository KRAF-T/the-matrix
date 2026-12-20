# Couverture géométrique de capteurs bas

90 scènes : une boîte de 0,10 × 0,10 m de section, hauteur 0,03 / 0,10 / 0,109 / 0,22 / 0,40 m, à 0,5 ou 1 m et aux neuf angles de −60° à +60° par pas de 15°. La scène est vide hors boîte ; capteurs bas montés à 0,075 m et LiDAR proxy à 0,39 m. Les 4 × 4 et 8 × 8 utilisent respectivement 16 et 64 rayons centraux sur 45° × 45° ; le TF-Luna est représenté par un seul rayon idéal et une portée minimale de 0,2 m.

Le proxy LiDAR détecte 9/9 positions angulaires pour la boîte de 0,40 m et 0/9 pour les hauteurs inférieures, aux deux distances. Le rayon directionnel voit au plus la position axiale. Selon la hauteur, le ToF 8 × 8 détecte trois des neuf angles ; le 4 × 4 en détecte zéro à trois. À 1 m, le 4 × 4 manque même certaines boîtes alignées car les zones sont modélisées par des rayons ponctuels.

Ce dernier résultat caractérise **l’échantillonnage simplifié**, pas les zones intégratrices réelles du VL53L8CX. Ces boîtes ne constituent pas des modèles validés de PAMI, pierre ou bordure. Aucun bruit optique, occultation, adversaire mobile, faux positif, faux négatif matériel ni freinage ne sont modélisés. Les angles mesurés sont des points discrets, non des angles morts continus. Résultats et commandes dans `results.json` et `manifest.json` ; utiliser un banc physique pour conclure à la couverture et à l’homologation.

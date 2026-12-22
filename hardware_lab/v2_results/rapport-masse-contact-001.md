# Masse robot et contact des cartons — essais exploratoires

## Hypothèses et modèle

Le châssis utilise une masse de contact provisoire de 6 kg par défaut, issue de l'hypothèse Rev D existante, et non d'une pesée. Les cartons font nominalement 90 g ; trois cartons représentent 270 g. `physical_provisional.robot_mass_kg`, `other_robot_mass_kg` et `robot_push_force_n` permettent de configurer les deux masses et le plafond de poussée (12 N par défaut). Avec le modèle moteur Rev D, la masse configurée est également appliquée à sa dynamique.

L'impulsion normale est bornée par la force et calculée à partir de la vitesse relative et de la masse réduite robot/charge, avec une approximation de la masse d'une pile alignée. L'impulsion tangentielle de rotation emploie la même approximation de masse : le moment d'inertie et les contacts excentrés ne sont pas résolus complètement. Le châssis est toujours un `CharacterBody3D` cinématique : son recul, les échanges d'énergie et les efforts des roues ne sont pas couplés physiquement aux cartons. Les 12 N, les frottements, la rigidité des cartons et la préhension restent à calibrer. Il ne s'agit pas d'une validation physique du robot réel.

## Poussée

La matrice [carton-mass-matrix-001](carton-mass-matrix-001/summary.json) passe ses 72 séries : moteurs Godot et Jolt, 120 et 240 Hz, cartons de 60/90/120 g, frottements supposés 0,2/0,4/0,6, translation et rotation. Chaque série vérifie notamment les cartons mobiles et le maintien des obstacles fixes. Dix journaux Jolt contiennent un avertissement de saturation du système de tâches ; ils limitent l'interprétation, malgré les critères réussis.

Un balayage standard à 120 Hz, carton de 90 g et frottement 0,4 a essayé des masses robot de 1, 6 et 12 kg : le carton libre s'est déplacé respectivement de 0,469, 0,476 et 0,477 m en quatre secondes. Les [traces](carton-robot-mass-sweep-001/) contiennent aussi le cas avec charge : à 12 kg, ce dernier déclare un blocage à 3,56 s malgré le déplacement du carton. Il faut investiguer ce cas ; le balayage ne prouve pas une relation calibrée entre masse et comportement réel.

Les huit contrôles de base passent, ainsi que les tests Godot collisions, pince, dynamique et politique de contact. La suite Python a exécuté 169 tests dont 37 ignorés, sans échec.

## Matchs de 100 secondes

| Condition | Graine | Acquisition observée | Transport échantillonné | Rotation échantillonnée | Déplacement relatif maximal observé des cartons supérieurs |
|---|---:|---:|---:|---:|---:|
| Dynamique idéale | 6 | 16,27 s | 0,557 m | 0,808 rad | 1,02 mm |
| Dynamique idéale | 17 | 17,72 s | 0,502 m | 0,842 rad | 1,13 mm |
| Dynamique nominale, scan télémètre et gyroscope | 6 | 61,62 s | 0,568 m | 0,850 rad | 0,85 mm |

Le temps d'acquisition indiqué est celui du premier échantillon de vérité qui la constate ; le journal du contrôleur nominal confirme la prise à 60,46 s. Les trois essais emploient Jolt, deux contrôleurs actifs, un départ réglementaire simulé, une carte connue, sans vision ; les matchs sont accélérés et les échantillons de vérité sont espacés au maximum de 2,33 à 2,58 s. Ces maxima ne garantissent pas l'absence de glissement entre observations. Les trois matchs finissent à 100 s ; le score partiel est 5–5 et ne comporte aucun placement de carton en zone. Le match nominal est un seul essai et ne démontre pas la robustesse multi-graines : une série précédente a échoué à saisir la pile.

Analyses et configurations : [idéal graine 6](carton-mass-match-seed6-001/analysis.json), [idéal graine 17](carton-mass-match-seed17-001/analysis.json), [nominal graine 6](carton-mass-match-nominal-001/analysis.json). Les journaux complets et les vidéos restent dans le dossier local des résultats expérimentaux ; seuls les résumés sont inclus dans la PR.

Pour progresser : peser le robot avec ses mécanismes et sa pile, mesurer la force de poussée et les frottements, puis comparer des essais réels reproductibles avec les traces simulées ; investiguer le blocage à 12 kg et répéter les matchs nominaux sur plusieurs graines, idéalement en temps réel avec un suivi plus dense.

## Revue de la PR

La protection des murs a été corrigée pour permettre un déplacement tangentiel sur les murs alignés aux axes ; un essai couvre les deux moteurs à 120 et 240 Hz. Après correction, les 72 séries de contact passent à nouveau ; [sept journaux Jolt contiennent un avertissement de saturation](carton-review-matrix/summary.json). Un nouveau [match nominal graine 6](carton-review-nominal/analysis.json), lancé avec `run_carton_match.py`, atteint 100 s, avec acquisition observée à 59,65 s, transport échantillonné de 0,574 m et rotation échantillonnée de 0,821 rad. Il ne valide pas de placement ; l'écart maximal entre deux observations atteint 2,07 s.

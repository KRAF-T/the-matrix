# Balayage d’adhérence : modèle de pile existant

Douze essais Godot sur la base V2 : 3 coefficients de friction hypothétiques × 4 accélérations, déplacement rectiligne de 0,30 m et vitesse plafonnée à 0,6 m/s. La pierre inférieure est saisie et les deux pierres supérieures sont initialement attachées dans tous les cas.

| μ supposé | 0,5 m/s² | 1,8 m/s² | 3,0 m/s² | 5,0 m/s² |
|---:|---|---|---|---|
| 0,2 | 2 pierres conservées | 2 | 0 | 0 |
| 0,4 | 2 | 2 | 2 | 0 |
| 0,7 | 2 | 2 | 2 | 2 |

Ces chiffres décrivent uniquement la règle de glissement du simulateur, ses pas de temps et son seuil de vitesse relative ; ils ne démontrent ni la force de serrage, ni la résistance du carton, ni le basculement, ni un comportement pendant une rotation. Les valeurs d’adhérence ne sont pas mesurées. Le banc téléporte la base selon une rampe et ne modélise pas la dynamique du châssis. Résultats bruts et commande dans `results.json` et `manifest.json`.

# V2 : caméra seule contre caméra et ToF au dernier segment

6/6 matchs appariés terminés ; trois graines et inversion des rôles si la série est complète. Les deux robots ont les mêmes capteurs physiques simulés ; seule la variante utilise le capteur annoncé.

| Profil | Graine | Variante | Score variante / témoin | Prises au premier essai variante / témoin | Approche→prise médiane s variante / témoin | Erreur pose p95 cm variante / témoin | Écart vitesse p95 m/s variante / témoin | Ticks collision pierre variante / témoin |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| nominal | 6 | yellow | 42 / 42 | 4/4 / 4/4 | 10.7 / 9.1 | 4.5 / 5.9 | 0.2 / 0.2 | 0 / 2 |
| nominal | 6 | blue | 34 / 42 | 3/4 / 4/4 | 11.4 / 8.1 | 5.3 / 4.9 | 0.2 / 0.2 | 0 / 0 |
| nominal | 7 | yellow | 42 / 42 | 4/4 / 4/4 | 10.3 / 8.4 | 4.9 / 5.2 | 0.2 / 0.2 | 0 / 0 |
| nominal | 7 | blue | 42 / 42 | 4/4 / 4/4 | 9.8 / 8.7 | 5.5 / 4.5 | 0.2 / 0.2 | 12 / 0 |
| nominal | 8 | yellow | 34 / 42 | 2/3 / 4/4 | 11.2 / 8.5 | 2.4 / 5.5 | 0.2 / 0.2 | 10 / 1 |
| nominal | 8 | blue | 42 / 42 | 4/4 / 4/4 | 10.5 / 8.1 | 5.5 / 3.9 | 0.2 / 0.2 | 2 / 0 |

La durée mesure l’entrée en APPROACH jusqu’à l’entrée en GRASP pour les séquences qui y parviennent : les échecs et cycles censurés ne sont pas inclus. Les prises au premier essai comptent les confirmations du simulateur, pas une preuve de transport stable ; les ticks sont des requêtes de collision, pas des contacts distincts. L’erreur de pose est calculée par interpolation de la trace privilégiée du superviseur au temps des estimations, sans retour vers les contrôleurs. L’écart de vitesse compare la commande à la dérivée de la pose vraie sur 0,2 s, sans compensation de retard : il mêle inertie, retard, glissement et commande, et ne constitue pas un diagnostic isolé. Les capteurs sont des rayons idéaux, sans modèle optique calibré ni incertitude constructeur ; les scores sont partiels, les robots interagissent, et les graines sont peu nombreuses.


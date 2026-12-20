# V2 : caméra seule contre caméra et TF-Luna en amont

6/6 matchs appariés terminés ; trois graines et inversion des rôles si la série est complète. Les deux robots ont les mêmes capteurs physiques simulés ; seule la variante utilise le capteur annoncé.

| Profil | Graine | Variante | Score variante / témoin | Prises au premier essai variante / témoin | Approche→prise médiane s variante / témoin | Erreur pose p95 cm variante / témoin | Écart vitesse p95 m/s variante / témoin | Ticks collision pierre variante / témoin |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| nominal | 6 | yellow | 42 / 42 | 4/4 / 4/4 | 7.0 / 8.5 | 8.2 / 5.5 | 0.2 / 0.2 | 6 / 1 |
| nominal | 6 | blue | 42 / 42 | 4/4 / 4/4 | 8.2 / 8.0 | 5.7 / 3.9 | 0.2 / 0.2 | 2 / 0 |
| nominal | 7 | yellow | 34 / 42 | 2/3 / 4/4 | 9.0 / 9.2 | 2.4 / 5.8 | 0.2 / 0.2 | 43 / 1 |
| nominal | 7 | blue | 29 / 42 | 3/4 / 4/4 | 8.0 / 8.0 | 5.8 / 4.7 | 0.2 / 0.2 | 39 / 2 |
| nominal | 8 | yellow | 42 / 26 | 4/4 / 2/3 | 7.5 / 11.2 | 3.9 / 6.6 | 0.2 / 0.2 | 3 / 5 |
| nominal | 8 | blue | 42 / 42 | 4/4 / 4/4 | 9.5 / 9.3 | 5.6 / 4.2 | 0.2 / 0.2 | 2 / 0 |

La durée mesure l’entrée en APPROACH jusqu’à l’entrée en GRASP pour les séquences qui y parviennent : les échecs et cycles censurés ne sont pas inclus. Les prises au premier essai comptent les confirmations du simulateur, pas une preuve de transport stable ; les ticks sont des requêtes de collision, pas des contacts distincts. L’erreur de pose est calculée par interpolation de la trace privilégiée du superviseur au temps des estimations, sans retour vers les contrôleurs. L’écart de vitesse compare la commande à la dérivée de la pose vraie sur 0,2 s, sans compensation de retard : il mêle inertie, retard, glissement et commande, et ne constitue pas un diagnostic isolé. Les capteurs sont des rayons idéaux, sans modèle optique calibré ni incertitude constructeur ; les scores sont partiels, les robots interagissent, et les graines sont peu nombreuses.

Le TF-Luna a une distance minimale simulée de 0,2 m ; il sert de garde sur l’approche éloignée puis passe le relais à la vision et à l’odométrie à une distance prédite de 0,23 m. La valeur de 0,23 m est une hypothèse logicielle ; la précision constructeur ±6 cm n’est pas reproduite.


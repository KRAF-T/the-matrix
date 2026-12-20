# Baseline V2 : matchs miroir

Commit 549ce454bf95dc077d6c603414b78f29d0db67e6; 9/9 matchs terminés. Deux équipes actives exécutent la même stratégie ; les deux couleurs sont présentes, mais il n’y a pas d’échange de stratégies distinctes.

| Profil | Graine | Score jaune / bleu | Prises confirmées jaune / bleu | Première panne jaune / bleu | Boucle p50 ms jaune / bleu |
|---|---:|---:|---:|---|---:|
| nominal | 6 | 34 / 42 | 3/4 / 4/4 | aucune / aucune | 22.9 / 23.1 |
| nominal | 7 | 34 / 42 | 3/5 / 4/4 | aucune / aucune | 22.7 / 22.7 |
| nominal | 8 | 10 / 10 | 0/0 / 0/0 | perception / perception | 23.3 / 23.4 |
| stress | 6 | 5 / 5 | 0/0 / 0/0 | perception / localization | 22.9 / 22.9 |
| stress | 7 | 0 / 5 | 0/0 / 0/0 | perception / localization | 24.1 / 24.0 |
| stress | 8 | 5 / 5 | 0/0 / 0/0 | timeout / localization | 25.1 / 25.1 |
| revd | 6 | 42 / 42 | 4/4 / 4/4 | aucune / aucune | 26.3 / 26.1 |
| revd | 7 | 42 / 42 | 4/5 / 4/4 | aucune / aucune | 26.2 / 26.0 |
| revd | 8 | 42 / 42 | 4/4 / 4/5 | aucune / aucune | 26.2 / 26.0 |

## Tentatives interrompues ou en échec

- stress graine 7 : stress_s7, code 1, score partiel déjà émis {'yellow': 0, 'blue': 5, 'partial': True}. Exclu de la moyenne selon la règle de sortie ; si un score existe, son exclusion peut introduire un biais. Voir supervisor.out.
- revd graine 6 : revd_s6, code 1, score partiel déjà émis {'yellow': 24, 'blue': 34, 'partial': True}. Exclu de la moyenne selon la règle de sortie ; si un score existe, son exclusion peut introduire un biais. Voir supervisor.out.

## Scores partiels moyens

- nominal : 3 matchs, jaune 26.00, bleu 31.33.
- stress : 3 matchs, jaune 3.33, bleu 5.00.
- revd : 3 matchs, jaune 42.00, bleu 42.00.

L’absence de résultat ou un essai interrompu ne valent pas zéro. Les deux robots interagissent, les trois graines ne suffisent pas à une estimation de fiabilité, et les contacts et la prise de pile sont simplifiés. La confiance estimée n’est pas une erreur de pose ; la trace indépendante de vérité terrain n’est pas encore présente dans cette série.

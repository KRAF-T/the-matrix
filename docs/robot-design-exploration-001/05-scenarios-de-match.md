# 5. Scénarios de match : budgets de temps et scores estimés

**Statut de tous les chiffres de cette page** : seul S1 s'appuie sur des mesures (série `m1…m5`, simulateur, adversaire passif ou en miroir). Les autres scénarios sont des **estimations** construites à partir du cycle mesuré et des hypothèses de [04](04-matrice-manipulation.md). Aucun n'est un score validé. Les points suivent le règlement de jeu v1.0, § E et § F.

Conventions : *meilleur cas* = tout réussit du premier coup ; *typique* = une reprise de prise ou un incident mineur par match, fréquence observée dans la série (4 échecs sur 33 tentatives de prise, 4 matchs-robot sur 10 sous 18 points) ; *échec* = incident majeur (construction renversée, blocage par l'adversaire).

## S1 — Stratégie actuelle : une pierre par trajet (variante A) — **mesuré en simulation**

| Poste | Temps |
|---|---|
| Init, sortie de zone, trajet et observation | 6,6 s |
| 3 cycles de pierre (≈ 26 s chacun) | ≈ 78 s |
| Retour | ≈ 10,5 s (8–17) |
| **Total** | ≈ 95 s sur 98 s utiles : **≈ 3 s de marge** |

- Trajets : 1 sortie, 3 cycles prise-dépose, 1 retour. 3 prises, 3 déposes.
- Score : meilleur cas 18 (3 + 5 + 10) ; **mesuré : 18 dans 6 cas sur 10, 13 dans 2, 10 dans 1, 6 dans 1** (moyenne 15).
- Prise ratée : ≈ +10 s. La 3ᵉ pierre est déposée à 88 s, le retour n'est pas terminé : 13 points (m2, m3).
- Retard ou contact au recul : mur renversé, 6 points (m1). Pile poussée au retour : 10 points (m1 bleu).
- Adversaire : un blocage de plus de 8 s fait abandonner toute la tâche (10 points, `full_blue_moving`).
- Actions bloquées par le simulateur : aucune pour ce scénario.

## S2 — Même stratégie, pince et séquence optimisées (variante B) — estimation

| Poste | Temps [hyp] |
|---|---|
| Init, sortie, observation | 6,6 s |
| 3 cycles à ≈ 17,5 s (alignement 3–4 s, dépose 2,5 s, transport 4,5 s) | ≈ 52 s |
| **Marge disponible** | ≈ 30 s : une reprise de prise, ou 1 à 2 pierres de plus dans une autre zone, ou le Graal |
| Retour | ≈ 10,5 s |

- Score : meilleur cas 19–20 (mur + 1–2 pierres + 10) ; typique 18 ; **une prise ratée ne coûte plus le retour complet**.
- Intérêt principal : **la fiabilité**. S2 permet aussi d'être arrêté en zone **avant 85 s**, condition de la stratégie A′ d'évitement des PAMI (voir [03](03-matrice-capteurs.md)).
- Hypothèses fragiles : tolérance de capture de ±10 mm grâce aux patins ; ouverture détectée sans attente fixe. À mesurer en essai P1.
- Simulateur : tolérances de prise codées en dur, à paramétrer (extension X1 de [06](06-experiences.md)).

## S3 — Transport de pile complète (variante D0) — estimation

| Poste | Temps [hyp] |
|---|---|
| Init, sortie, observation | 6,6 s |
| Mur 1 : pile de `q_-0.465_back` vers `wall_diag_back` (alignement 4–8 s, prise et levée 2 s, transport lent à ≤ 1 m/s² 8–10 s, dépose et recul 3–5 s) | 22–28 s |
| Trajet vers la carrière avant (≈ 1,3 m) | ≈ 5 s |
| Mur 2 : pile de `q_-0.465_front` vers `wall_diag_front` | 22–28 s |
| Mur 3 (seulement si `t + cycle + retour ≤ 96 s`) : carrière du fond vers `wall_back`, géométrie à vérifier | 27–33 s |
| Retour | ≈ 10,5 s |

- Score : meilleur cas **34** (3 murs × 8 + 10) ; typique **26** (2 murs + 10) ; une pile qui s'effondre en transport donne 1 à 3 points pour ce trajet. Plancher ≈ 18.
- Trajets : 3 prises au lieu de 9 pour le même nombre de pierres.
- Prise ratée ou pile qui bascule : poser sur place si c'est en zone ; sinon abandonner la pile et passer à la suivante. Ne pas reconstruire.
- Adversaire : la carrière centrale est évitée. Vider rapidement ses propres carrières rapproche le moment où **toutes** les carrières seront vides et où l'adversaire pourra voler des pierres (jeu § E.1.b, FAQ #406) : effet faible mais réel.
- Actions bloquées par le simulateur : **la levée d'une pierre qui porte d'autres pierres est refusée** (`gripper.gd`, `payload_clear`). Il faut l'extension X2 avant toute simulation.
- Prérequis : réponse des arbitres sur I-6 et I-4 ; hauteur réelle d'une pile (330 mm + levée ≤ 350 mm) ; essai P3 de stabilité.

## S4 — Nouvelle possibilité de manipulation : tours (variante E) — estimation

| Poste | Temps [hyp] |
|---|---|
| Init, sortie, observation | 6,6 s |
| 2 tours à ≈ 30 s (prise, redressement, pose dans un cercle de Ø 200 mm) | ≈ 60 s |
| 1 pierre en mur (A) ou rien | 0–26 s |
| Retour | ≈ 10,5 s |

- Score : meilleur cas 22–23 (2 tours × 6 + 0–1 + 10) ; typique 16 (1 tour) ; complexité mécanique élevée.
- Combinée à D0 (un mur par pile, puis une tour) : 8 + 6 + 10 = 24 en ≈ 72 s [hyp], soit moins que S3 seul pour bien plus de complexité.
- La porte (+20, une seule par château) n'est pas chiffrée : la pose du linteau entre 320 et 430 mm se heurte à la hauteur de 350 mm des actionneurs (FAQ #374).
- Simulateur : **non simulable**. Pas de pierre debout, pas de score pour les tours.
- Conclusion : **à n'explorer qu'après S3**, sauf si D0 est refusé par les arbitres.

## S5 — Stratégie conservatrice : fiabilité et retour final

Règle : réserver le retour mesuré **plus 5 s**. N'entamer une pierre que si `t + cycle_estimé + retour + 5 ≤ 90 s`. Retour démarré au plus tard à 80 s.

| Base | Contenu | Arrêt en zone | Score typique estimé |
|---|---|---|---|
| A (cycle de 26 s) | 2 pierres, puis 3ᵉ seulement si elle est déposée avant ≈ 72 s | ≈ 75–85 s | 12 (2 + 10) à 18 |
| B (cycle de 17,5 s) | mur de 3 pierres | **≈ 70 s** | **18**, compatible avec A′ (arrêt avant 85 s) |
| D0 | 1 seul mur par pile | ≈ 45 s | 18 |

- Intérêt : plancher élevé, homologation simple, aucun risque de pénalité de fin de match (−50 points si le robot bouge après 100 s).
- Une variante S5-A ne demande **aucun matériel** : seulement la nouvelle garde de temps. Avec les causes de perte observées en série, elle aurait évité les pertes de m2 et m3 en sacrifiant la 3ᵉ pierre, mais elle n'aurait rien changé à m1.

## 5.6 Comparaison

| Scénario | Meilleur cas | Typique | Échec | Matériel nouveau | Prérequis réglementaire | Simulable aujourd'hui |
|---|---|---|---|---|---|---|
| S1 actuel | 18 | 15 (mesuré, moyenne) | 6–10 | — | — | oui |
| S2 pince optimisée | 19–20 | 18 | 13–18 | patins, capteur d'ouverture | — | après X1 |
| **S3 pile complète** | **34** | **26** | 18 | aucun (D0) ou mors hauts (D1) | **I-6, I-4** | après X2 |
| S4 tours | 22–24 | 16 | 10 | poignet ou butée | — | non |
| S5 conservatrice | 18 | 12–18 | 10 | — | — | oui |

Hors pierres (ordre de grandeur, non simulé) : Graal en château, 5 points, plus 5 par niveau (jusqu'à 25) ; PAMI, 5 par douve, plus 5 ; boulets, 5 (+15). Ces actions se cumulent avec tous les scénarios. Leur coût en temps robot est faible pour le PAMI, mais le Graal mobilise la pince. **L'équipe doit arbitrer** leur priorité face à l'optimisation des pierres (voir [08](08-inconnues-et-decisions.md)).

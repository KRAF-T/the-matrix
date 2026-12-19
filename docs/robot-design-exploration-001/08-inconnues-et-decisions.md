# 8. Inconnues, hypothèses et décisions pour l'équipe

## Questions aux arbitres

À envoyer par la FAQ (https://www.eurobot.org/faq/) ou à referee@eurobot.org. Une réponse d'arbitre référent est officielle (jeu § A).

| # | Question | Pourquoi elle décide |
|---|---|---|
| Q1 (I-6) | Un robot peut-il saisir une pile complète de 3 pierres d'une carrière et la poser telle quelle dans une zone de mur ? Le mur obtenu est-il compté (+5 et 3 × 1) ? | Condition de S3 (meilleur cas estimé de 26 à 34 points) |
| Q2 (I-4) | Une pierre ou une pile tenue par le robot entre-t-elle dans le calcul du périmètre de 1 400 mm (§ F.3) ? | L'étude V3 est à 2,5 mm de la limite avec une pierre |
| Q3 (I-1) | Lors de l'homologation, comment la détection des PAMI adverses est-elle vérifiée (obstacle bas, PAMI réel, hauteur) ? La démonstration « arrêté en zone avant 85 s » (FAQ #78) est-elle suffisante ? | Choix entre E (capteurs bas) et A′ |
| Q4 | Une distance ou un temps d'arrêt minimal est-il attendu à l'homologation ? | Dimensionne les marges et la vitesse |
| Q5 (I-8) | Pour une porte, un actionneur peut-il dépasser 350 mm le temps de poser le linteau dans la zone de construction ? (FAQ #374 semble répondre non) | Ferme ou rouvre la piste porte (+20) |

## Hypothèses de ce dossier (à invalider en priorité)

| Hypothèse | Utilisée dans | Vérification |
|---|---|---|
| Patins de centrage : capture à ±10 mm sans élargir l'ouverture | S2 | P1 |
| Une pile tenue par la pierre du bas reste stable à ≤ 1 m/s² | S3 | P3 |
| Pile réelle ≤ 340 mm (3 cartons de 110 mm nominaux) | S3 (hauteur ≤ 350 mm) | mesure de 10 cartons de lots différents |
| Décélération réelle de 0,8 à 4 m/s² | § 3.3 | P2 |
| Latence totale de la chaîne LiDAR ≈ 0,3–0,4 s | § 3.3 | horodatage sur la carte embarquée |
| Cycle de tour ≈ 30 s | S4 | P6 |
| Les cycles simulés (≈ 26 s) sont proches des cycles réels | toutes | P1 et P2, puis réinjection |
| VL53L8CX : détection d'un PAMI gris à ≈ 1 m sous éclairage de salle | E | P4 et P5 |

## Inconnues non couvertes par les expériences proposées

- Comportement et vitesse des robots adverses réels ; stratégies d'obstruction.
- Éclairage et vinyle de la salle de La Roche-sur-Yon (5–8 mai 2027).
- Densité des pierres selon l'organisateur (jeu § G.2).
- Forme des PAMI adverses (couleur, transparence, ajourage).

## Décisions qui reviennent à l'équipe

1. **Priorité Graal ou optimisation des pierres.** Un Graal de niveau 2 vaut 15 points et un mur 8 points : l'un et l'autre mobilisent la pince. L'étude ne tranche pas, car le Graal est hors de son périmètre et non simulé. À arbitrer avant de dessiner une nouvelle pince.
2. **Philosophie d'évitement des PAMI** : matériel (E, ≈ 150–200 € et une intégration) ou calendrier (A′, gratuit mais il fige la fin de stratégie à 85 s). Dépend de Q3.
3. **Budget de risque** : viser le meilleur cas (S3) ou le plancher (S5) pour les premières rencontres. Recommandation : homologuer et jouer d'abord S5 ou S2, puis introduire S3 une fois validé.
4. **Ressources** : qui réalise X0, X1 et X2 (simulateur) et qui réalise P1 à P3 (atelier) ? Ces deux chantiers sont parallélisables.
5. **Pince V3** : faut-il geler le dessin actuel ? Recommandation : non, tant que P1 (patins) et P3 (pile) ne sont pas faits. Les deux résultats peuvent modifier la forme des mors, mais pas l'architecture de levage.

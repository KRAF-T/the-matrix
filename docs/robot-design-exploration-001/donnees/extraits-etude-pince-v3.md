# Extraits de l'étude pince V3 cités par le dossier

**Accès** : l'étude `ROBOT-STONE-LIFT-V3` existe seulement sur le poste qui a rédigé ce dossier (`CDR_STL/ROBOT-STONE-LIFT-V3/`, hors de tout dépôt Git). Une recherche de code GitHub dans l'organisation KRAF-T, le 19/12/2026, ne l'a pas trouvée ailleurs. **Elle n'est donc pas accessible à l'équipe** tant qu'elle n'est pas publiée. Les passages utilisés sont reproduits ci-dessous, tels quels, avec l'empreinte de leur fichier source pour permettre une vérification ultérieure.

| Fichier source | SHA-256 au 19/12/2026 |
|---|---|
| `ROBOT-STONE-LIFT-V3/CONCEPTION/INTEGRATION_TRANSMISSIONS.md` | `72941a814d9dd7a306eb5ced60c28dc9b313646f1385440732d4d38afe097729` |
| `ROBOT-STONE-LIFT-V3/CONCEPTION/DECISION_ARCHITECTURE.md` | `bae123e45e0844344fdcb54dafbc71e205c569e53624606a783b54b213b7dbc8` |

## INTEGRATION_TRANSMISSIONS.md, section « Enveloppes et blocages » (ligne 35)

> L'enveloppe convexe des volumes nominaux modélisés, calculée par `calcul_transmissions.py`, vaut 1183,639 mm départ, 1251,561 mm ouvert, 1245,289 mm en prise robot seul, 1397,489 mm avec pierre ; sommet du treuil représenté 343,5 mm. Elle inclut les moteurs, tambour, renvoi et poulies simplifiés mais omet fils, vis, supports, retenues, certains flasques et saillies. Le calcul suppose l'enveloppe de poulie Ø16 et le châssis-boîte 285² ; il n'est pas un contrôle exact des composants fabriqués ni une conformité. Le seuil de 1400 avec pierre reste réglementairement ambigu ; avec 2,511 mm de marge nominale, il n'est pas raisonnable de considérer ce cas réglé.

Utilisé dans : 01 § 1.1, 04 (variantes A et D0), README (constat 5).

## DECISION_ARCHITECTURE.md

Ligne 28 (mors) :
> La traverse porte deux coulisseaux guidés horizontalement ; leurs contacts internes sont nominalement à x=±120 mm en départ, ±163 mm ouverts et ±160 mm en prise.

Ligne 32 (levage) :
> Course 225 mm = 5,625 tours de poulie. À 100 tr/min à vide seulement, le calcul idéal donne 3,38 s, sans charge ni accélération : ne pas utiliser comme temps de cycle réel.

Ligne 16 (hypothèses communes) :
> Les hypothèses communes sont base 285 × 285 mm, dessus 80–90 mm, carton 320 × 110 × 110 mm, masse nominale 90 g, centres z=55, 165 et 275 mm, dégagement à 280 mm.

Utilisé dans : 01 § 1.1 et § 1.3, 06 (S-2d).

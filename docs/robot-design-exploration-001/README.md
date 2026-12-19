# ROBOT-DESIGN-EXPLORATION-001 — Synthèse décisionnelle

*Capteurs d'évitement et actionneurs pour améliorer les stratégies de match. Dossier d'aide à la décision, 19 décembre 2026.*

> **Statut des chiffres** : **mesuré-sim** = traces du simulateur dans `runs/` ; **estimé** = calcul à partir d'hypothèses explicites ; **nominal** = fiche constructeur. Aucun score de ce dossier n'est validé sur le robot physique. Le score du simulateur est partiel : pierres, murs et arrivée seulement.

## Ce que disent les données

1. **Les 18 points ne sont pas reproductibles.** Sur 10 matchs simulés (graines 1 à 5, deux couleurs) : 18 points dans 6 cas, 13 dans 2, 10 dans 1 et 6 dans 1 (moyenne 15, mesuré-sim). Ces résultats correspondent à la stratégie du commit `363d159`. Ils se recalculent depuis le dépôt avec `tools/verify_results.py` (voir [09](09-reproductibilite.md)).
2. **Le temps se perd autour de la pierre, pas en roulant.** Un cycle dure ≈ 26 s par pierre, dont ≈ 8 s d'alignement (tolérance de 2,5 mm) et ≈ 6 s de « transport » pour 0,19 m de distance, en reculs et rotations. Trois pierres et le retour laissent **≈ 3 s de marge** : une prise ratée coûte 5 points d'arrivée.
3. **Les pertes viennent de contacts avec nos propres constructions** (mur renversé au recul, pile poussée au retour) **et d'un abandon après blocage** par l'adversaire. Aucun compteur de contacts n'existe aujourd'hui.
4. **Le LiDAR à 390 mm ne voit que le mât adverse.** Il ne voit ni les PAMI (150–175 mm, sans mât), ni les pierres, ni les bordures. Or le règlement exige la détection des **robots et PAMI** adverses (général § F.6). La FAQ #78 admet une exemption si la stratégie rend la collision impossible.
5. **Le périmètre est un verrou.** Le modèle simulé de la pince est hors gabarit (≈ 1 520 mm). L'étude V3 annonce 1 397,5 mm avec une pierre, soit 2,5 mm sous 1 400. **Toute solution qui élargit l'emprise est exclue ; un stockage vertical est gratuit.**
6. **Une carrière a déjà la forme d'un mur** (3 pierres horizontales empilées). La FAQ #198 confirme qu'il n'y a aucune limite au nombre de pierres portées.

## Les 3 pistes à examiner en premier

| # | Piste | Gain espéré (estimé) | Complexité | Preuve nécessaire pour décider |
|---|---|---|---|---|
| **1** | **Transport de pile complète (D0)** : la pince actuelle saisit la pierre du bas et lève la pile de 5 à 10 mm. **Un trajet par mur au lieu de trois.** | Typique ≈ 26 points, meilleur cas ≈ 34 (2 à 3 murs + arrivée), contre 15 aujourd'hui en moyenne | Faible en matériel (aucun actionneur en principe), moyenne pour le simulateur (extension X2) | (a) Accord écrit des arbitres (Q1) ; (b) essai P3 : pile stable à ≤ 1 m/s² et en rotation, pile réelle ≤ 340 mm ; (c) S-3b : ≥ 2 murs dans 70 % de 40 essais |
| **2** | **Pince et séquence optimisées + garde de retour (B + S5)** : patins de centrage (capture ±10 mm), dépose sans attente fixe, retour réservé | +0 à 2 points en meilleur cas, mais **≈ 30 s de marge** : plancher typique de 18 et arrêt en zone avant 85 s possible | Faible | P1 (temps et tolérance réels) ; S-2a et S-3a : moyenne ≥ 17,5 et P(18) ≥ 85 % sur 40 essais |
| **3** | **Évitement : LiDAR conservé + ceinture ToF multizone basse (E, VL53L8CX)**, ou exclusion stratégique (A′) selon la réponse des arbitres | Conformité à l'homologation (évite −30 points ou un refus) ; moins d'arrêts inutiles si la zone d'arrêt est réduite à bon escient | Moyenne pour E (6 à 8 modules, ≈ 150–200 €, filtrage du sol et des pierres) ; nulle pour A′ | Q3 aux arbitres ; P4 et P5 (détection PAMI, mât, pierre, sous éclairage) ; S-4c : 0 contact avec un PAMI |

**Non recommandé à ce stade** : la porte (+20 points, mais le linteau est à 320–430 mm et les actionneurs sont limités à 350 mm) ; le transport de pierres côte à côte (périmètre) ; les capteurs directionnels sans LiDAR (C) ; la caméra comme capteur de sécurité. **À arbitrer par l'équipe** : le Graal (15–20 points possibles, hors périmètre de cette étude) face à l'optimisation des pierres.

## Prochaines actions (parallélisables)

- **Arbitres** : envoyer Q1 à Q5 ([08](08-inconnues-et-decisions.md#questions-aux-arbitres)).
- **Simulateur** : X0 (série et compteur de contacts) → S-1 (référence sur 40 essais) → X1 → X2.
- **Atelier** : P1, P2, P3 avec une dizaine de cartons RAJA BLFA01, puis P4 et P5 avec LD06, TF-Luna et VL53L8CX.
- Ne pas engager de refonte mécanique avant P1, P3 et la réponse à Q1.

## Contenu du dossier

| Fichier | Contenu |
|---|---|
| [01-etat-de-reference.md](01-etat-de-reference.md) | Géométrie, actionneurs, capteurs, limites du modèle, chronologie mesurée, instrumentation manquante |
| [02-reglement-homologation.md](02-reglement-homologation.md) | Règles citées (jeu v1.0, général v1.4), interprétations I-1 à I-9, FAQ vérifiée en ligne |
| [03-matrice-capteurs.md](03-matrice-capteurs.md) | Architectures A à E, distance d'arrêt, angles morts |
| [04-matrice-manipulation.md](04-matrice-manipulation.md) | Variantes A à F (pince, piles, tours, Graal) |
| [05-scenarios-de-match.md](05-scenarios-de-match.md) | S1 à S5 : budgets de 100 s, fourchettes de score, cas d'échec |
| [06-experiences.md](06-experiences.md) | Extensions du simulateur X0 à X7, protocole en 5 niveaux, essais physiques P1 à P7 |
| [07-sources.md](07-sources.md) | Règlement, FAQ, fiches constructeur (`CDR_STL/docs/datasheets/`) |
| [08-inconnues-et-decisions.md](08-inconnues-et-decisions.md) | Questions aux arbitres, hypothèses, décisions d'équipe |
| [09-reproductibilite.md](09-reproductibilite.md) | Version du code, configuration, commandes, vérification des résultats, accès aux sources |
| `donnees/` | Résultats bruts légers des 14 matchs-robot cités, manifeste des sources externes, extraits de l'étude V3 |
| `tools/` | `verify_results.py` (revérification), `extract_runs.py` (extraction depuis `runs/`), `fetch_sources.sh` (sources externes), `phases.py`, `perimeter.py` |

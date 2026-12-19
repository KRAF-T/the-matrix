# 7. Sources

**Accès de l'équipe** : toutes les sources externes sont publiques. Leurs URL et empreintes figurent dans [`donnees/sources_externes.sha256`](donnees/sources_externes.sha256), et `tools/fetch_sources.sh` les télécharge et les vérifie (voir [09 § 9.4](09-reproductibilite.md#94-accès-de-léquipe-aux-sources)). Les chemins `CDR_STL/…` désignent les copies archivées sur le poste d'origine, hors dépôt.

## 7.1 Règlement (URL publiques ; copie archivée hors dépôt dans `CDR_STL/docs/official/Eurobot-2027/`)

| Document | Version | Sections utilisées |
|---|---|---|
| Règlement Eurobot et Eurobot Junior 2027 ([PDF](https://www.eurobot.org/wp-content/uploads/2026/10/Eurobot2027_Rules_FR.pdf), sha256 `66ade856…`) | OFFICIELLE 1.0 | § A (FAQ officielle), § C, § D.3 (salle du trône), § D.4 (pierres, carrières, remparts, Graal, boulets), § E.1 (constructions, stockage, vol), § E.2 (Graal), § E.3 (retour), § E.4 (attaque, 85 s), § F (points), § G.2 (matériaux, masse de 90 g) |
| Règlement général Eurobot Senior ([PDF](https://www.eurobot.org/wp-content/uploads/2026/10/Eurobot_General_Rules_SR_FR.pdf), sha256 `ca628664…`) | OFFICIELLE 1.4 | § F.1, § F.3 (périmètre et hauteur), § F.4.c (arrêt d'urgence), § F.4.d (lasers), § F.5, § F.6 (évitement, mât de balise, visibilité), § F.7 (PAMI), § G.4 (dispositif déporté), § G.6 (ArUco), § H.2 à H.4 (match, pénalités), § I.3 (homologation) |
| Tapis officiel (`table.svg`, dans `playmat.zip` de la [page Eurobot 2027](https://www.eurobot.org/eurobot-contest/eurobot-2027/)) | archive officielle | zones de construction et salle du trône (via `autonomy/field.py`) |

## 7.2 Vérification en ligne des versions et de la FAQ

Vérification faite le 19/12/2026. Détail dans [02 § 2.6](02-reglement-homologation.md#26-précisions-officielles-et-versions-plus-récentes-vérifiées-le-19122026).
- Page Eurobot 2027 : https://www.eurobot.org/eurobot-contest/eurobot-2027/ (publiée le 17/10/2026, mêmes fichiers, pas d'erratum, checklist « soon »).
- Règlement Coupe de France : https://www.coupederobotique.fr/edition-2027/reglement-2027/ (mémentos d'homologation « à venir »).
- FAQ : https://www.eurobot.org/faq/. Entrées #4, #12, #36, #78, #96, #106, #143, #198, #229, #281, #335, #365, #374, #406 et #412 (liens dans 02 § 2.6).

## 7.3 Fiches constructeur (URL publiques ; copies archivées hors dépôt dans `CDR_STL/docs/datasheets/`)

| Capteur | Document | URL d'origine |
|---|---|---|
| Benewake TF-Luna | PD-TF-Luna-Datasheet-A05 ; manuel utilisateur | https://en.benewake.com/uploadfiles/2025/04/20250430174501874.pdf ; https://en.benewake.com/uploadfiles/2024/08/20240814105818242.pdf |
| Benewake TFmini-S | PD-TFmini-S-Datasheet-A01 | https://en.benewake.com/uploadfiles/2024/04/20240426140025367.pdf |
| Benewake TFmini Plus | PD-TFmini-Plus-Datasheet-A07 | https://en.benewake.com/uploadfiles/2024/04/20240426135842086.pdf |
| ST VL53L5CX | DS13754 Rev 13 | https://www.st.com/resource/en/datasheet/vl53l5cx.pdf |
| ST VL53L8CX | DS14161 Rev 12 | https://www.st.com/resource/en/datasheet/vl53l8cx.pdf |
| ST VL53L1X | DS12385 Rev 8 | https://www.st.com/resource/en/datasheet/vl53l1x.pdf |
| LDROBOT STL-19P | Datasheet V1.0 (hébergée par Waveshare) | https://files.waveshare.com/wiki/D500-LiDAR-Kit/LDROBOT_STL-19P_Datasheet_EN_v1.0(1).pdf |
| LDROBOT LD06 | copie de revendeur (Inno-maker), identique à l'octet près à `CDR_STL/docs/LDROBOT_LD06_Datasheet.pdf` | https://enacrobotique.github.io/doc/datasheets/LDROBOT_LD06_Datasheet.pdf |

Prix indicatifs relevés dans des résultats de recherche de revendeurs, non vérifiés et susceptibles d'avoir changé : TF-Luna ≈ 27–36 € ; LD06 ≈ 69 $ ; carte Pololu VL53L5CX 19,95 $ (#3417) ou VL53L8CX 24,95 $ (#3419) ; kit D500 (STL-19P) ≈ 93–96 $. Le RPLIDAR C1 a été cité, mais ses caractéristiques n'ont pas été vérifiées dans la fiche.

## 7.4 Dépôt et études internes

- `docs/full-match-strategy.md`, `docs/perception-driven-match.md`, `docs/perception-driven-match-validation.md`, `docs/dual-robot-match-status.md`, `docs/lidar-fidelity.md`.
- Code : `gripper.gd`, `lidar.gd`, `arena.gd`, `drivetrain.gd`, `mecanum.gd`, `dynamics_profiles.json`, `lidar_profiles.json`, `sensor_config.json`, `autonomy/{field,lidar,control,scoring,timeline}.py`, `autonomy/configs/full_match.json`.
- Traces : `runs/series/m1…m5`, `runs/full22`, `runs/full_dashboard`, `runs/full_blue_moving`, `runs/baseline0`.
- Études pince : `CDR_STL/ROBOT-STONE-LIFT-V3/CONCEPTION/DECISION_ARCHITECTURE.md`, `INTEGRATION_TRANSMISSIONS.md` (périmètres 1 183,6 / 1 251,6 / 1 397,5 mm). **Non publiées, donc inaccessibles à l'équipe** : passages cités et empreintes dans [`donnees/extraits-etude-pince-v3.md`](donnees/extraits-etude-pince-v3.md).
- Traces : extrait léger versionné dans [`donnees/`](donnees/), traces complètes dans `runs/` (hors dépôt, empreintes dans `donnees/sources_sha256.json`).

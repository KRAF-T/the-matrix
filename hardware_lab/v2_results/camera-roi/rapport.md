# Détection sur images rendues : résolution et ROI

Images JPEG effectivement produites par le simulateur, caméra centrale fixe ; les configurations et timestamps sont enregistrés dans `frames.json`. La ROI centrale est fixée sans vérité terrain. La valeur est le temps médian de détection ArUco, hors décodage, plus le coût de préparation indiqué séparément. Trois exécutions par image. Ceci ne mesure ni position estimée ni fiabilité en match.

| Résolution | Scénario | Images | Mode | Détection médiane ms | Préparation médiane ms | Images avec tag robot 6 |
|---|---|---:|---|---:|---:|---:|
| legacy | central_stationary | 5 | full | 1.4 | 0.0 | 0/5 |
| legacy | central_stationary | 5 | fixed_centre_roi | 0.8 | 0.0 | 0/5 |
| legacy | central_stationary | 5 | downsample_half | 0.5 | 0.0 | 0/5 |
| legacy | central_degraded | 5 | full | 1.5 | 0.0 | 0/5 |
| legacy | central_degraded | 5 | fixed_centre_roi | 0.7 | 0.0 | 0/5 |
| legacy | central_degraded | 5 | downsample_half | 0.5 | 0.0 | 0/5 |
| legacy | central_occluded | 5 | full | 1.2 | 0.0 | 0/5 |
| legacy | central_occluded | 5 | fixed_centre_roi | 0.6 | 0.0 | 0/5 |
| legacy | central_occluded | 5 | downsample_half | 0.4 | 0.0 | 0/5 |
| hawkeye_reference | central_stationary | 5 | full | 27.8 | 0.0 | 5/5 |
| hawkeye_reference | central_stationary | 5 | fixed_centre_roi | 9.7 | 0.0 | 0/5 |
| hawkeye_reference | central_stationary | 5 | downsample_half | 8.8 | 0.3 | 5/5 |
| hawkeye_reference | central_degraded | 5 | full | 66.8 | 0.0 | 5/5 |
| hawkeye_reference | central_degraded | 5 | fixed_centre_roi | 17.0 | 0.0 | 0/5 |
| hawkeye_reference | central_degraded | 5 | downsample_half | 13.6 | 0.3 | 5/5 |
| hawkeye_reference | central_occluded | 5 | full | 24.4 | 0.0 | 5/5 |
| hawkeye_reference | central_occluded | 5 | fixed_centre_roi | 7.8 | 0.0 | 0/5 |
| hawkeye_reference | central_occluded | 5 | downsample_half | 8.3 | 0.3 | 5/5 |

Scénarios distincts et petit échantillon ; la comparaison de ROI et du plein format utilise la même image dans chaque scénario. Une absence dans la ROI peut être due au cadrage. L’occlusion, le bruit et le flou sont simulés, sans calibration physique Hawkeye. Les durées excluent acquisition, transport et décodage ; elles ne sont pas un budget temps réel complet.

L’occultant simulé est un panneau centré devant la caméra ; dans ces cinq images, il ne masque pas le tag 6. Ce scénario ne mesure donc pas une disparition temporaire de la balise ni un temps de récupération de localisation.

#!/usr/bin/env python3
import json
from pathlib import Path
import statistics
import sys
root=Path(sys.argv[1]); runs=json.loads((root/'frames.json').read_text())
lines=['# Détection sur images rendues : résolution et ROI', '',
       'Images JPEG effectivement produites par le simulateur, caméra centrale fixe ; les configurations et timestamps sont enregistrés dans `frames.json`. La ROI centrale est fixée sans vérité terrain. La valeur est le temps médian de détection ArUco, hors décodage, plus le coût de préparation indiqué séparément. Trois exécutions par image. Ceci ne mesure ni position estimée ni fiabilité en match.', '',
       '| Résolution | Scénario | Images | Mode | Détection médiane ms | Préparation médiane ms | Images avec tag robot 6 |',
       '|---|---|---:|---|---:|---:|---:|']
for run in runs:
    for mode in ('full','fixed_centre_roi','downsample_half'):
        frames=run['frames']; med=statistics.median(f['modes'][mode]['median_detection_ms'] for f in frames)
        prep=statistics.median(f['modes'][mode]['preprocess_ms'] for f in frames)
        found=sum(6 in f['modes'][mode]['ids'] for f in frames)
        lines.append(f"| {run['profile']} | {run['scenario']} | {len(frames)} | {mode} | {med:.1f} | {prep:.1f} | {found}/{len(frames)} |")
lines += ['', 'Scénarios distincts et petit échantillon ; la comparaison de ROI et du plein format utilise la même image dans chaque scénario. Une absence dans la ROI peut être due au cadrage. L’occlusion, le bruit et le flou sont simulés, sans calibration physique Hawkeye. Les durées excluent acquisition, transport et décodage ; elles ne sont pas un budget temps réel complet.', '']
lines += ['L’occultant simulé est un panneau centré devant la caméra ; dans ces images, il ne masque pas le tag 6. Ce scénario ne mesure ni disparition de balise ni récupération de localisation.', '']
(root/'rapport.md').write_text('\n'.join(lines)); print('\n'.join(lines))

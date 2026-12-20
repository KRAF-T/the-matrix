#!/usr/bin/env python3
"""Write a concise, explicit partial/completed active-opponent report."""
import argparse
from collections import Counter
import json
from pathlib import Path
import statistics
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory', type=Path)
    args = p.parse_args()
    root = args.directory.resolve()
    subprocess.run([sys.executable, str(ROOT / 'hardware_lab/summarize_dual_series.py'), str(root)],
                   cwd=ROOT, check=True, stdout=subprocess.DEVNULL)
    data = json.loads((root / 'analysis.json').read_text())
    lines = ['# Matchs à deux robots actifs', '',
             f"Statut : **{data['completed_matches']} matchs terminés sur {data['expected_matches']} prévus**.", '',
             'La variante transporte une pile ; le témoin utilise une pierre par trajet. '
             'À chaque graine et profil, les rôles sont inversés entre jaune et bleu. '
             'Les scores sont partiels, calculés après match et excluent les actions non simulées.', '',
             '| Profil | Couleur de la variante | Terminés | Moyenne variante | Moyenne témoin |',
             '|---|---|---:|---:|---:|']
    for group in data['groups']:
        f = lambda n: '—' if n is None else f'{n:.1f}'
        lines.append(f"| {group['profile']} | {group['variant_team']} | {group['completed']}/{group['requested']} | "
                     f"{f(group['variant_mean_partial_score'])} | {f(group['reference_mean_partial_score'])} |")
    lines += ['', '## Séquences des contrôleurs', '',
              '| Profil | Couleur variante | Contrôleur | Prises confirmées / tentatives | Premier lâcher moyen | Événements d’échec |',
              '|---|---|---|---:|---:|---:|']
    for group in data['groups']:
        members = [r for r in data['matches'] if r['status'] == 'completed' and
                   r['profile'] == group['profile'] and r['variant_team'] == group['variant_team']]
        for role in ('variant', 'reference'):
            entries = [r[role + '_controller'] for r in members if r[role + '_controller']['log_status'] == 'present']
            attempts = sum(e['grasp_attempts'] for e in entries)
            successes = sum(e['grasp_successes'] for e in entries)
            releases = [e['first_release_s'] for e in entries if e['first_release_s'] is not None]
            timing = f"{statistics.mean(releases):.1f} s ({len(releases)} matchs)" if releases else '—'
            failures = sum(e['failure_events'] for e in entries)
            label = 'pile' if role == 'variant' else 'témoin'
            lines.append(f"| {group['profile']} | {group['variant_team']} | {label} | {successes}/{attempts} | {timing} | {failures} |")
    lines += ['', 'Le premier lâcher est mesuré depuis le début du match et ne représente pas seul un cycle complet. '
              'Les confirmations `holding` sont idéalisées par le simulateur.', '',
              '## Matchs terminés', '',
              '| Profil | Graine | Variante | Score variante | Score témoin | Ticks pierre variante | Ticks pierre témoin |',
              '|---|---:|---|---:|---:|---:|---:|']
    for row in data['matches']:
        if row['status'] != 'completed':
            lines.append(f"| {row['profile']} | {row['seed']} | {row['variant_team']} | erreur | erreur | — | — |")
            continue
        v = (row.get('variant_collision_ticks') or {}).get('stone', '—')
        r = (row.get('reference_collision_ticks') or {}).get('stone', '—')
        lines.append(f"| {row['profile']} | {row['seed']} | {row['variant_team']} | {row['variant_score']} | {row['reference_score']} | {v} | {r} |")
    lines += ['', 'Le profil stress modifie traction, dynamique moteur, encodeurs et IMU ; '
              'le frottement carton/carton et les forces de serrage ne sont pas calibrés ni balayés dans cette série. '
              'Les ticks représentent seulement des collisions détectées par les requêtes de mouvement ; '
              'ils ne sont ni des contacts distincts ni un comptage complet. Le banc a aussi montré '
              'une divergence possible entre immobilisation et retour de collision.', '',
              'Les matchs par rôle interagissent : les deux scores d’un même match ne sont pas des '
              'échantillons indépendants. Cinq graines restent insuffisantes pour une preuve de fiabilité. '
              'Les erreurs et tentatives interrompues ne sont pas comptées comme des scores nuls. '
              'Consulter [analysis.json](analysis.json), [summary.json](summary.json) et les journaux de chaque cas.', '']
    if data['completed_matches'] == data['expected_matches']:
        lines += ['## Lecture des résultats complets', '']
        for profile in ('nominal', 'stress'):
            entries = [r for r in data['matches'] if r['status'] == 'completed' and r['profile'] == profile]
            if not entries:
                continue
            variant_mean = statistics.mean(r['variant_score'] for r in entries)
            reference_mean = statistics.mean(r['reference_score'] for r in entries)
            lines.append(f"Sur les {len(entries)} matchs {profile}, les moyennes partielles sont "
                         f"{variant_mean:.1f} pour la variante et {reference_mean:.1f} pour le témoin.")
            for role, name in (('variant', 'variante'), ('reference', 'témoin')):
                controls = [r[role + '_controller'] for r in entries]
                attempts = sum(c.get('grasp_attempts', 0) for c in controls)
                successes = sum(c.get('grasp_successes', 0) for c in controls)
                failures = Counter((c.get('first_failure') or {}).get('type', 'aucun') for c in controls)
                lines.append(f"Pour {'la' if role == 'variant' else 'le'} {name} : {successes} prises confirmées sur {attempts} tentatives ; "
                             f"premiers échecs consignés : {dict(failures)}.")
            lines.append('')
        lines += ['Ces causes peuvent se combiner et reflètent les journaux du contrôleur, pas un diagnostic matériel. '
                  'Les capteurs expérimentaux de distance ne pilotaient pas ces matchs ; leur '
                  'comparaison en boucle fermée (rendered-mecanum, rapport historique introuvable) a été effectuée dans un banc distinct.', '']
    (root / 'rapport.md').write_text('\n'.join(lines))
    print(root / 'rapport.md')


if __name__ == '__main__':
    main()

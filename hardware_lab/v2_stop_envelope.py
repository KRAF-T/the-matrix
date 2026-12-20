#!/usr/bin/env python3
"""Illustrative reaction plus constant-deceleration stopping-distance sweep."""
import argparse
import csv
import itertools
import json
from pathlib import Path


def stop_distance(speed_m_s, latency_s, decel_m_s2):
    if speed_m_s < 0 or latency_s < 0 or decel_m_s2 <= 0:
        raise ValueError('speed and latency must be nonnegative and deceleration positive')
    return speed_m_s * latency_s + speed_m_s**2 / (2 * decel_m_s2)


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--out',required=True); a=p.parse_args()
    root=Path(a.out); root.mkdir(parents=True,exist_ok=False)
    assumptions={'speed_m_s':[.35,.6,1.2], 'latency_s':[.05,.15,.3], 'decel_m_s2':[.5,1.0,2.5],
                 'provenance':'illustrative parameter ranges, not measured stopping performance',
                 'limitations':'constant speed during response and constant deceleration; no uncertainty, jerk, collision, slopes or obstacle detection model'}
    rows=[{'speed_m_s':v,'latency_s':t,'decel_m_s2':a,'distance_m':stop_distance(v,t,a)}
          for v,t,a in itertools.product(assumptions['speed_m_s'],assumptions['latency_s'],assumptions['decel_m_s2'])]
    with (root/'stopping.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]); w.writeheader(); w.writerows(rows)
    (root/'assumptions.json').write_text(json.dumps(assumptions,indent=2))
    (root/'README.md').write_text('''# Distances d’arrêt illustratives\n\n27 cas : d = v·t + v²/(2a), vitesse constante pendant la réaction puis décélération constante. Paramètres hypothétiques, non mesurés. Pas de marge de sécurité, de saccade, de collision, de faux négatif ni de pente : ne convient ni à une homologation ni à un seuil d’arrêt réel. Les tests physiques doivent mesurer toute la chaîne de perception et de commande. Reproduction : `python hardware_lab/v2_stop_envelope.py --out <dossier>`.\n''')
    print(f'{len(rows)} scenarios -> {root}')

if __name__=='__main__': main()

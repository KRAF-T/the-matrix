#!/usr/bin/env python3
"""Illustrative quasistatic stack envelope, not a simulator or physical validation."""
import argparse
import csv
import itertools
import json
from pathlib import Path

G = 9.81

def envelope(mass_per_stone_kg, jaw_mu, interstone_mu, acceleration_m_s2, safety_factor=2.0,
             depth_m=.110, height_m=.109):
    if min(mass_per_stone_kg, jaw_mu, interstone_mu, safety_factor, depth_m, height_m) <= 0 or acceleration_m_s2 < 0:
        raise ValueError('positive mass, friction, dimensions and safety factor required')
    # Two equal horizontal jaw normal forces support all three stones. Vertical dynamic loads ignored.
    normal_per_jaw_n = safety_factor * 3 * mass_per_stone_kg * G / (2 * jaw_mu)
    slide_limit = interstone_mu * G
    # Top two equal stones, CoM 0.109 m above their support plane, 0.055 m half-depth.
    toppling_limit = G * (depth_m / 2) / height_m
    return {'mass_per_stone_kg':mass_per_stone_kg,'jaw_mu_assumed':jaw_mu,
            'interstone_mu_assumed':interstone_mu,'horizontal_acceleration_m_s2':acceleration_m_s2,
            'jaw_normal_per_side_n_min_with_sf':normal_per_jaw_n,'safety_factor':safety_factor,
            'ideal_slide_limit_m_s2':slide_limit,'ideal_topple_limit_m_s2':toppling_limit,
            'ideal_slide_margin_m_s2':slide_limit-acceleration_m_s2,
            'ideal_topple_margin_m_s2':toppling_limit-acceleration_m_s2}


def main():
    ap=argparse.ArgumentParser(description=__doc__); ap.add_argument('--out',required=True); a=ap.parse_args()
    root=Path(a.out); root.mkdir(parents=True,exist_ok=False)
    assumptions={'mass_per_stone_kg':[.05,.09,.15], 'jaw_mu':[.2,.4,.7], 'interstone_mu':[.2,.4,.7],
                 'horizontal_acceleration_m_s2':[.5,1.8,3.0,5.0], 'safety_factor':2.0,
                 'stone_depth_m':.110,'stone_height_m':.109,
                 'provenance':'0.09 kg and geometry simulator constants; all other sweep values are hypothetical, not measurements',
                 'limitations':'rigid equal blocks; no impacts, rotation, pressure distribution, cardboard crushing, deformation or force dynamics'}
    rows=[envelope(*p) for p in itertools.product(assumptions['mass_per_stone_kg'],assumptions['jaw_mu'],
              assumptions['interstone_mu'],assumptions['horizontal_acceleration_m_s2'])]
    with (root/'envelope.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0]); writer.writeheader(); writer.writerows(rows)
    (root/'assumptions.json').write_text(json.dumps(assumptions,indent=2))
    (root/'README.md').write_text('''# Enveloppe statique illustrative de pile\n\n108 combinaisons hypothétiques, calculées par `python hardware_lab/v2_stack_envelope.py --out <dossier>`.\nCe n’est ni une simulation de contact ni une validation physique. La masse de 0,09 kg et les dimensions sont des constantes du simulateur ; les autres masses et coefficients sont des hypothèses.\n\nDeux mâchoires symétriques supportent trois pierres : N par mâchoire ≥ facteur × 3m·g/(2μ_mâchoire). Le facteur 2 ne garantit pas la sécurité : l’accélération verticale, l’écrasement du carton, la distribution de pression et les couples sont omis. Les deux pierres supérieures, traitées comme un bloc rigide, glissent si a > μ_inter·g et basculent idéalement si a > g·(profondeur/2)/hauteur de leur centre de masse. Les marges négatives ne sont que des indicateurs de ces modèles simplifiés. La rotation, les chocs, les contacts entre pierres et l’asservissement ne sont pas représentés.\n''')
    print(f'{len(rows)} scenarios -> {root}')

if __name__=='__main__': main()

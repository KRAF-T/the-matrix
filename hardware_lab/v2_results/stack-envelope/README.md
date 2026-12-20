# Enveloppe statique illustrative de pile

108 combinaisons hypothétiques, calculées par `python hardware_lab/v2_stack_envelope.py --out <dossier>`.
Ce n’est ni une simulation de contact ni une validation physique. La masse de 0,09 kg et les dimensions sont des constantes du simulateur ; les autres masses et coefficients sont des hypothèses.

Deux mâchoires symétriques supportent trois pierres : N par mâchoire ≥ facteur × 3m·g/(2μ_mâchoire). Le facteur 2 ne garantit pas la sécurité : l’accélération verticale, l’écrasement du carton, la distribution de pression et les couples sont omis. Les deux pierres supérieures, traitées comme un bloc rigide, glissent si a > μ_inter·g et basculent idéalement si a > g·(profondeur/2)/hauteur de leur centre de masse. Les marges négatives ne sont que des indicateurs de ces modèles simplifiés. La rotation, les chocs, les contacts entre pierres et l’asservissement ne sont pas représentés.

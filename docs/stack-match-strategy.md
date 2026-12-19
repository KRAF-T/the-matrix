# Match rapide « pile entière » — côté jaune

Variante du [match complet](full-match-strategy.md) : le robot saisit la **pierre du bas** d'une pile de carrière
et emporte les trois pierres d'un coup, ce qui construit un mur (3 pierres à plat empilées) en un seul trajet. Les
déplacements entre les chantiers visent **1,2 m/s**. Le robot bleu reste inerte (`--dual-idle`).

```sh
python -m autonomy.run --config autonomy/configs/stack_fast.json --out runs/X --launch-godot --no-record \
  --godot-arg=--dual-idle --godot-arg=--dashboard
python -m autonomy.scoring runs/X
```

Code : `autonomy/stack_match.py` (`"strategy_class": "stack"`), configuration `autonomy/configs/stack_fast.json`.

## Hypothèses de simulation ajoutées

Toutes sont activées par `stack_fast.json` seulement ; sans elles le simulateur garde son comportement d'origine.

| Clé | Valeur | Effet |
|---|---|---|
| `simulation.robot_max_speed_m_s` | 1,2 | vitesse correspondant à une commande normalisée de 1 (défaut 0,35) |
| `simulation.robot_max_turn_rad_s` | 3,0 | rotation correspondante (défaut 1,6) |
| `simulation.dynamics_overrides.drivetrain.max_wheel_rad_s` | 30 | les roues de 42 mm plafonnaient à 18 rad/s, soit 0,76 m/s |
| `physical_provisional.gripper.carry_stack` | `true` | les pierres posées à plat sur la pierre saisie suivent la pince |
| `physical_provisional.gripper.stack_lift_m` | 0,012 | une pile portée n'est levée que de 12 mm (le haut reste sous le LiDAR, à 0,39 m) |
| `physical_provisional.gripper.stack_friction_mu` | 0,4 | frottement carton sur carton supposé |

Le programme lit la même valeur `robot_max_speed_m_s` pour mettre ses commandes à l'échelle (`apply_bridge_limits`).

**Modèle de la pile portée.** Les pierres du dessus ne sont tenues que par frottement : leur vitesse horizontale
ne peut varier que de μ·g (3,9 m/s² pour μ = 0,4). Si la pierre saisie s'en écarte de plus de 3 cm/s (freinage
brutal, départ sec, choc), elles sont libérées avec leur propre vitesse et glissent ou tombent (statut
`pile glissée`). Ni le basculement d'une pile sous l'accélération, ni l'effort de serrage nécessaire pour soulever
330 g par la pierre du bas ne sont modélisés. **La faisabilité mécanique de la prise par le bas sur la pince V3
réelle reste à vérifier.**

## Stratégie

1. Un cycle par pile : observation de la pile (tag du haut), alignement fin, mâchoires au niveau 1, fermeture,
   levée de 12 mm, recul, rotation, trajet, dépose, ouverture, recul.
2. Ordre : `q_-1.080_back → wall_back`, `q_-0.465_back → wall_diag_back`, puis les mêmes côté `front`, et enfin
   `q_center_back → wall_centre` si le temps le permet. Les piles extérieures passent d'abord : leur point
   d'observation est à 17 cm du mur diagonal, qui ne doit pas encore exister.
3. Vitesses : 1,2 m/s et 2,5 m/s² à vide, 1,2 m/s et 1,8 m/s² avec la pile (sous μ·g). L'alignement et la prise
   gardent les limites lentes et précises de la stratégie de référence.
4. **Rotations sûres.** Les mâchoires ouvertes, ou une pile portée, balaient environ 0,37 m autour du robot.
   Tourner près d'un mur construit, d'une pile ou de la bordure les fait accrocher. Avant chaque grand changement
   de cap, le robot glisse donc sans tourner, jamais vers ses mâchoires, jusqu'à un point libre sur 0,40 m, puis
   tourne sur place.
5. **Itinéraires.** Rayon d'inflation de 0,28 m. Le passage entre les deux murs diagonaux vers la salle du trône
   ne fait qu'environ 0,55 m : faute de chemin, des rayons de 0,24 puis 0,215 m sont essayés, et le trajet se fait
   alors à 0,5 m/s. La ligne droite à travers les obstacles de la version de référence ne sert qu'en dernier recours.
6. La pose de dépose est choisie du côté de la zone d'où le robot peut reculer sans sortir de la table.
7. Garde-temps : 22 s par pile, retour estimé à 0,8 m/s ; le retour est forcé à 90 s.

## Fréquence de la boucle de commande

Les gains et vitesses sont réglés pour la boucle d'un programme seul (~36 ms par tour, ~28 Hz). Godot ne lit les commandes qu'une fois
par image affichée : en match à deux robots actifs, avec le dashboard, la boucle de chaque programme tombe à ~8 Hz et
les robots oscillaient autour de chaque objectif (5 et 0 points). La stratégie mesure donc la période de sa boucle ;
au-delà de 75 ms, elle limite le gain de position à 0,4 / période, réduit vitesse, accélération et rotation en
proportion, et diminue les commandes minimales pour qu'un pas de boucle reste dans la tolérance (événement
`rate_adapted` dans le journal).

Match miroir (`stack` des deux côtés, dashboard) :

| Réglage du simulateur | Boucle | Jaune | Bleu |
|---|---|---|---|
| sans adaptation | 8 Hz | 5 | 0 |
| adaptation | 8–9 Hz | 3–16 | 8–21 |
| + caméras d'angle désactivées (`cameras.lateral.enabled: false`) | 10 Hz | 24 | 16 |
| + Godot lancé avec `--disable-vsync` | 12 Hz | 34 | 29 |

Pour lancer ce match miroir (environnement Python avec numpy et OpenCV activé, depuis la racine du dépôt) :

```sh
python3 match_supervisor.py autonomy/configs/supervisor-stack-mirror.json
```

Les journaux des deux programmes sont écrits dans `runs/mirror/`. La config capteurs
`examples/configs/stack-fast-mirror.json` est celle que `autonomy.run` produit pour `stack_fast.json` (graine 0), avec
`cameras.lateral.enabled: false` ; à régénérer si `stack_fast.json` change. L'option `engine_args` du supervisor
place des options moteur de Godot (ici `--disable-vsync`) avant `--path`.

Analyse détaillée : [control-loop-rate-oscillation.md](control-loop-rate-oscillation.md).

## Tests

* `godot --headless --path . --script res://tests/gripper_stack.gd -- --physics` : prise par le bas, levée,
  déplacement à 1,5 m/s² (la pile suit), dépose en mur de trois niveaux, puis départ brutal (les deux pierres du
  dessus sont libérées).
* Les tests `gripper`, `collisions` et `mecanum` existants passent sans changement (option désactivée par défaut).

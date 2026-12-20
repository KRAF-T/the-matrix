# Inventaire des travaux et état de la base V2

## Base et coordination

La copie `hardware-lab-v2` est isolée des répertoires de travail des autres agents et du précédent laboratoire. Elle part de la PR [#16](https://github.com/KRAF-T/the-matrix/pull/16) à `7247561`, qui contient déjà la [#15](https://github.com/KRAF-T/the-matrix/pull/15) ; elle intègre localement la [#13](https://github.com/KRAF-T/the-matrix/pull/13) à `5d3d2cf` puis le rapport de la [#14](https://github.com/KRAF-T/the-matrix/pull/14) à `39e0aa5`. Ces PR étaient ouvertes au moment de la consultation. La fusion locale est `549ce45` ; elle n’a pas été publiée ni fusionnée dans les branches des autres agents. Le seul conflit de fusion concernait la liste des tests à deux robots et a été résolu en conservant les scénarios des deux branches.

Après import des ressources Godot, la base passe 62/62 régressions Godot et 15 tests du contrôleur stabilisé. Le test `gripper_stack` a été reproduit en échec avec le mode `--sensor-foundations` : ce mode lance un flux sans match et la boucle physique s’interrompt avant d’avancer la pince. En mode `--physics`, conforme au commentaire du test, la prise, le déplacement à 1,5 m/s², la dépose et la libération lors du départ brutal passent ; `tests/run_godot_regressions.py` classe désormais ce test dans ce mode. Cela ne démontre ni l’effort de serrage ni la stabilité physique d’une vraie pile.

## Résultats précédents conservés

Le répertoire `/Users/arthur.escriou/workspace/CDR_STL/hardware-lab-main/hardware_lab/results` est préservé intact, avec journaux, manifestes, paramètres et sources archivées ; ses ~835 Mo ne sont pas dupliqués dans la nouvelle copie. Les codes de banc hors résultats ont été copiés dans `hardware_lab/` comme référence, **pas encore tous portés ni validés** sur les nouvelles interfaces.

| Résultat précédent | Statut en V2 |
|---|---|
| Approches caméra, capteurs, ToF et mécanismes expérimentaux ; rapports `rendered-*` | À reproduire sur base V2 avec versions des paramètres et capteurs réalistes. |
| `dual-active-evaluated`, `range-active-directional-v2`, `range-active-tof` | Historiques : ancienne boucle et stratégie pile différentes ; ne pas comparer leurs scores comme baseline V2. |
| `beacon-stress-720`, `rapport-deux-cameras-stress.md` | Hypothèses et diagnostics de visibilité utiles ; à réévaluer avec la boucle stable et les images 16 MP / ROI demandées. |
| TF-Luna historique | Non représentatif du TF-Luna physique : 2 cm de portée minimale et arrêt vers 4,5 cm contre 20 cm minimum dans le manuel du constructeur ; les expériences doivent être repensées. |
| Contact, centrage et pince expérimentale | Prototypes de simulation conservés ; vérifier les interactions avec la nouvelle pince de la PR 15 avant tout port. |

## Hypothèses spécifiques à la nouvelle base

- La PR 16 rapporte environ 44 Hz en médiane et quatre matchs miroir sur cinq à 42–42 ou 42–37 ; ces résultats de PR sont des simulations historiques et ne remplacent pas la [nouvelle baseline](baseline/manifest.json).
- La PR 15 fixe une consigne maximale de 1,2 m/s ; la valeur réelle atteinte dépend de la distance, du profil moteur, de la charge et du modèle. La pince de pile est une abstraction : les pierres supérieures sont attachées cinématiquement puis libérées selon un critère de vitesse relatif et de friction ; ni pression de mâchoire, écrasement du carton, ni basculement réaliste ne sont représentés.
- Le profil Rev D utilise des dimensions, une masse et des paramètres partiellement estimés. Son changement de gabarit et de rayon de roue n’est pas identique aux hypothèses nominales ou stress ; les deux robots reçoivent le même gabarit, mais l’empreinte fixe du planificateur et du score doit être auditée pour les autres dimensions.
- La série miroir utilise une même stratégie pour les deux couleurs. Les deux couleurs sont observées simultanément, mais l’échange de rôles entre deux stratégies distinctes est à prévoir pour une ablation ; une répétition de la même configuration n’est pas un échange de stratégies.
- La baseline actuelle journalise les événements de stratégie et la boucle ; une trace de vérité terrain réservée au superviseur est encore nécessaire pour attribuer quantitativement les erreurs de pose, de commande et de manipulation. Ne pas déduire une erreur de pose de la confiance estimée seule.

# SIMULATION-BATCH-SCALE-001 — simulation par lots, reproductible et parallélisable

Ce document décrit ce qui a été construit pour exécuter le simulateur de match (Godot 4.7.1, programmes Python/Rust,
PAMI, station) **en campagnes parallèles sur serveur Linux**, sans bureau ni intervention humaine, avec une **horloge
virtuelle** optionnelle. Les mesures sont dans [`batch-benchmark.md`](batch-benchmark.md). Branche : `simulation-batch-scale-001`.

Ce qui a été **mesuré**, **non mesuré** et **non fait** est séparé explicitement (section 9). Rien ici ne promet une
identité bit à bit entre plateformes.

## 1. Résumé

| Besoin | Livré | Statut |
|---|---|---|
| Lancer N matchs en parallèle, isolés | `python -m batch.campaign run` (`batch/`) | mesuré sur macOS (M3 Pro) |
| Horloge virtuelle (pas physique fixe) | `--virtual-clock` Godot + shim Python (`batch/vclock*.py`) | identique à elle-même sur les configurations de la section 4.5, pas au-delà |
| Balises distribuées, PAMI et station dans le lanceur | section `beacons` des campagnes | mesuré sur macOS, ports et répertoires par match |
| Mode headless sans rendu caméra | profil `headless: true` (`--headless`) | mesuré |
| Mode headless **avec** rendu caméra réel | profil `headless: false`, `render_main: false`, `display: xvfb` | mesuré sur macOS (Metal) et dans le conteneur Linux (llvmpipe) |
| Image Docker Linux | `docker/Dockerfile`, `docker/entrypoint.sh` | exécutée en arm64 (VM Docker Desktop) et en amd64 **émulé** ; serveur physique **non testé** |
| Rapports comparatifs | `python -m batch.analyze report/compare/csv` | mesuré |

## 2. Audit et sources de non-déterminisme

Machine de mesure : Apple M3 Pro, 12 cœurs, 36 Go, macOS, Godot 4.7.1 (GL Compatibility → Metal), Python 3.12,
numpy 2.5.5, opencv-python 4.14.0.94. Machine **partagée** : une autre session lançait des matchs en même temps
(charge 3 à 12 pendant les campagnes ; elle est enregistrée dans chaque `campaign.json`).

Ce qui existait déjà et a été conservé : les caméras sont des SubViewports `UPDATE_DISABLED`/`UPDATE_ONCE`, dessinés
uniquement aux instants du planificateur (`RenderingServer.force_draw` isolé) ; la physique tourne à 120 Hz sur le temps
simulé ; les latences capteurs sont en temps simulé (`sensor_scheduler.gd`, `latency_s`).

Sources de non-déterminisme identifiées (D1–D9) et traitement :

| # | Source | Effet observé | Traitement |
|---|---|---|---|
| D1 | Contrôleurs/PAMI/station sont des processus à l'heure murale (`sleep`, `monotonic`) | positions des PAMI identiques, mais l'instant exact des commandes varie | horloge virtuelle (shim) |
| D2 | Nombre de ticks physiques avant le départ (chute/repos des pierres) dépend du temps réel | hash des pierres différent dès t=0,03 s | `--vclock-settle-ticks` (480 ticks fixes) |
| D3 | Le serveur physique Godot continuait à avancer pendant l'attente du verrou | pierres en avance sur le temps simulé | `PhysicsServer3D.set_active(false)` hors pas accordé |
| D4 | Threads réveillés au même instant virtuel (course à l'ordonnanceur OS) | boucles `n`/`pose_t` différents au même instant | shim : exécution **un thread à la fois**, ordre fixe |
| D5 | Images caméra poussées en TCP à l'heure murale | une image vue à l'époque E ou E+1 | acquittement explicite (4.2) : Godot annonce le nombre de paquets écrits par port, le programme n'est au repos qu'après les avoir consommés |
| D6 | Commandes envoyées avant l'octroi, pas encore lues par le bridge | commande appliquée à un tick ou au suivant | l'octroi n'est appliqué qu'après 3 frames de traitement |
| D6b | Tirages aléatoires radio PAMI dans l'ordre d'arrivée des requêtes de deux processus | pertes/gigue attribuées à d'autres messages | envois radio triés (temps, émetteur) au tick suivant (horloge virtuelle seulement) |
| D6c | Ordre d'arrivée des deux requêtes `start` | la première arrivée recevait `started: false`, dormait 50 ms et commençait 6 ticks après l'autre, selon la charge | la réponse à `start` est retenue jusqu'à ce que les deux soient prêts (`match_bridge.gd`) |
| D7 | Randomisation des hash Python (ordre des `set`) | ordre de décision | `PYTHONHASHSEED=0` sous horloge virtuelle |
| D8 | Threads BLAS/OpenCV | ordre de réduction flottante | `controller_threads` (profil) |
| D9 | Flottants et rendu GPU entre plateformes | écarts numériques | **non traité, aucune promesse** |

## 3. Modes de simulation

Un *profil* (dans le fichier de campagne) choisit le mode ; tous les profils sont comparables aux mêmes seeds.

| Clé de profil | Valeurs | Effet |
|---|---|---|
| `clock` | `realtime` (défaut) · `virtual` | horloge murale ou virtuelle (section 4) |
| `headless` | `true` · `false` | `true` : `--headless`, **pas de rendu** (tests physique/PAMI, caméras `off`) ; `false` : rendu réel des caméras |
| `render_main` | `true` · `false` | `false` : la vue principale n'est pas dessinée (`render_loop_enabled=false`), seules les caméras sont rendues aux instants planifiés |
| `cameras` | `on` · `off` | `off` : aucune caméra (la station est lancée `--no-cameras`) |
| `display` | `xvfb` | enveloppe le lancement dans `xvfb-run` (Linux) |
| `engine_args`, `godot_args`, `godot_env`, `env` | | options moteur, environnement (ex. `LIBGL_ALWAYS_SOFTWARE`, `LP_NUM_THREADS`) |
| `sensor_overlay` | objet | **réduction de fidélité explicite** (ex. `camera_resolution_px`, fréquence, qualité JPEG) |
| `fidelity` | texte | étiquette affichée dans les rapports : toute réduction doit y être écrite |
| `perf_log` | bool | active le journal de performance de Godot (`perf.jsonl`) |
| `controller_threads` | entier | `OMP/OPENBLAS/MKL/NUMEXPR_NUM_THREADS` et threads OpenCV des programmes |
| `trace_every` | entier | pas (en ticks) de la trace physique (6 par défaut = 20 Hz) |

Aucun mode ne remplace une caméra par la vérité terrain : le rendu et l'encodage JPEG sont toujours réels dès que
`headless` est faux. Le mode `headless: true` n'a pas de caméra du tout et sert aux tests de physique et de PAMI.

Comparaison des options de rendu demandées :

| Option | Utilisable | Mesuré ici |
|---|---|---|
| GPU + écran virtuel | oui (`RENDER_MODE=display`) | non (pas de GPU Linux) ; macOS Metal : oui |
| CPU Mesa llvmpipe | oui (`RENDER_MODE=cpu`, `xvfb-run`) | oui, en conteneur arm64 |
| SubViewports seuls, sans vue principale ni tableau de bord | oui (`render_main: false`) | oui |
| Acquisition aux seuls instants du planificateur | déjà le cas | coût par image dans `perf.jsonl` |

## 4. Horloge virtuelle

### 4.1 Principe

Un pas fixe (le tick physique, 1/120 s). Le temps maître `T` vit dans le superviseur (`batch/vclock.py`).
À chaque pas : (1) le superviseur **octroie** à Godot le temps `T_suivant` (`grant`, réponse différée jusqu'à
l'atteinte) ; (2) il diffuse `T_suivant` aux processus Python ; (3) chaque processus réveille ses threads dont
l'échéance est passée, puis annonce qu'il est **au repos** avec son prochain réveil ; (4) `T_suivant` = plus petit
réveil annoncé, arrondi à la grille de ticks, entre 1 tick et `max_step_s` (0,1 s). Pas d'attente murale : un match
tourne à la vitesse du calcul.

- Les latences modélisées (capteurs, radio PAMI, pertes, gigue, redémarrages) restent en temps **simulé**.
- Le mode temps réel reste le défaut (`clock: realtime`).
- Le temps simulé 0 = l'instant virtuel où les deux contrôleurs sont prêts ; avant, un nombre **fixe** de ticks
  laisse reposer les pierres.

### 4.2 Shim Python (`batch/vclock_site/sitecustomize.py`)

Injecté par `PYTHONPATH` uniquement si `MATRIX_VCLOCK_ADDR` est défini. Le code des programmes de match **n'est pas
modifié**. Virtualisés : `time.sleep/monotonic/perf_counter/time` (+ `_ns`), le délai des sockets UDP (`settimeout` puis
`recvfrom`), `threading.Condition.wait` (donc `Event`,
`Queue.get/put(timeout=)`, `Semaphore`, …), `Thread.join`. Non virtualisés : `Lock.acquire(timeout=)`, sous-processus.
Les threads rendus exécutables ensemble sont lancés **un à la fois** dans un ordre fixe.

**Acquittement des images** (remplace l'ancienne attente murale `settle_wall_s`) :

1. avec chaque instant, Godot indique combien de paquets il a écrits sur chaque port caméra (`camera_sent`) ; il ne
   répond au `grant` qu'après écriture complète et lecteur authentifié ;
2. `camera_stream.frames` (seul point de lecture, SDK et balises compris) acquitte un paquet quand l'appelant l'a
   consommé ; le processus n'exécute aucune échéance du nouvel instant tant qu'il lui en manque ;
3. les datagrammes UDP des balises sont comptés à l'envoi et à la réception ; le temps n'avance pas tant que le
   destinataire ne les a pas lus.

Un délai de sécurité de 10 s reste côté Godot ; s'il est atteint, le pas est compté dans `forced_steps` (0 dans toutes
les campagnes mesurées). Les horodatages d'acquisition des capteurs et `clock_sync` suivent l'horloge virtuelle.
Les lectures caméra gardent leurs timeouts, comptés en temps simulé. Avant le départ du match, les programmes sont
libérés **ensemble**, et le simulateur ne répond à `start` que lorsque les deux robots l'ont envoyé : les deux
apprennent le départ au même instant virtuel. Au-delà de 8 s murales d'attente, la réponse part quand même et le pas
est compté comme forcé.

**Mode strict** (`virtual_clock.strict`) : à la première barrière forcée (processus qui ne se met pas au repos,
datagramme perdu, image non écrite, attente de `start` dépassée), le match est arrêté sans score. Le lanceur
l'active par défaut et classe le match `invalid`, donc hors des agrégats ; `"virtual_clock": {"strict": false}` dans
un profil le désactive. Un lancement direct de `match_supervisor.py` ne l'est pas par défaut.

### 4.3 Limites connues

1. **Python uniquement.** Les programmes Rust restent en temps réel.
2. Un thread qui se bloque sur un verrou réel détenu par un thread endormi en temps virtuel attend le timeout du pas.
3. Le temps de calcul des balises est un **modèle**, pas une mesure : `processing.model`
   (`fixed_ms + per_megapixel_ms × Mpx`, gigue tirée de `(seed, balise, image)`), puis `time_scale` et `extra_ms`.
   Sans indication, l'horloge virtuelle utilise 2 + 5,5 ms/Mpx (13,4 ms en 1920×1080, calé sur la médiane de ce Mac,
   **pas un Raspberry Pi**). Les programmes des robots et la station restent à temps de calcul nul.
4. En ordre forcé (balises), un datagramme peut être horodaté à l'arrivée avec l'instant précédent (≤ 1 pas).
5. Pas d'identité entre plateformes (D9). Incompatible avec `observation_path` et `dashboard`.

### 4.4 Divergences : cause trouvée et méthode

Les écarts observés jusque-là à 0,75 s venaient du départ (D6c), pas du rendu ni de la physique. La comparaison tick par
tick montrait une première différence au tick 480, sur la première commande de pince d'un robot (tick 480 ou 486).
Le robot en retard sautait deux itérations de contrôle, son biais gyro différait très légèrement, et l'écart de pose
devenait visible à 0,75 s avant de changer le score (42-42 ou 42-29 sur la même graine à 3 workers).

Pour chercher une autre divergence : `"tick_log": true` dans un profil (ou `--tick-log=<fichier>` côté Godot), puis

```bash
python -m batch.divergence runA/tick_log.jsonl.gz runB/tick_log.jsonl.gz
```

Le journal contient, par tick : commandes reçues, poses et vitesses de roues au bit près, empreinte des pierres,
mesures livrées (encodeurs, IMU, lidar) et empreinte de chaque image JPEG. Compter environ 130 000 lignes par match.

### 4.5 Configurations réellement validées

« Identique » veut dire : journaux tick par tick égaux sur tous les canaux, horloge virtuelle stricte, même commit,
même machine.

| Configuration (Mac M3 Pro, GPU Metal, Godot 4.7.1) | Graines | Charges comparées | Résultat | Commit |
|---|---|---|---|---|
| `mirror-cameras`, 6 caméras, `virtual_noview` | 202, 203 | 1 et 4 workers (6 matchs) | **identique** | `c665f2c` |
| `mirror-cameras` | 202, 203 | 1, 3 et 8 workers | **identique** | code de `755a3db` |
| `distributed` : balises 2 équipes, PAMI, station | 202 | 1 et 2 workers (3 matchs) | **identique** | `c665f2c` |
| `distributed` | 202 | 1 et 4 workers | **identique** | code de `755a3db` |
| `distributed` : balises 2 équipes, PAMI, station | 202 | 1 et 4 workers, 4 répétitions chacun (8 matchs) | **identique** | `8f44aac` |
| `coord_stack`, 7 scénarios sur 8 (balises, PAMI, station, lien d'intention) | 101–103 | 1 et 4 workers (21 paires) | **identique** | `8f44aac` |
| `coord_stack`, `net_saturated` | 101–103 | 1 et 4 workers (3 paires) | **divergent** (3/3) | `8f44aac` |
| `coord_stack`, `net_saturated`, avec le délai UDP virtuel | 101–103 | 1 et 4 workers (3 paires) | **identique** | correctif du délai UDP |
| `mirror-cameras` (trace physique à 20 Hz seulement) | 201–204 | 1, 2, 4, 8 workers (201, 202) ; 4 et 8 (203, 204) | **identique** | `8f44aac` |
| `pami-validation` (trace physique à 20 Hz) | 11 | 1 et 4 workers, 10 répétitions | **identique** ; journaux de décision différents à 4 workers | `8f44aac` |

| Conteneur Linux (Docker Desktop, sans GPU) | Ce qui a été vérifié | Reproductibilité |
|---|---|---|
| arm64, llvmpipe | matchs complets à 6 caméras, mode strict | **non** : le rendu donne deux variantes d'images pour la même scène (10 et 2 sur 12 lancements), y compris avec `LP_NUM_THREADS=1` ; scores observés 42-42 et 27-29 sur la graine 202. Cause non élucidée |
| amd64 **émulé**, llvmpipe | un match à 6 caméras : ok, 42-42, 0 pas forcé, 747 s (avant le correctif d'attente de la fin du repos) | non mesurée |

Le mode strict ne détecte **pas** cette variation du rendu : il garantit l'ordre des événements, pas les pixels.

**Hors de ces configurations, rien n'est démontré.** En particulier :

* le **temps réel** n'est pas reproductible et ne le sera pas par ces corrections ;
* aucune identité **entre machines, architectures ou pilotes graphiques** n'a été établie ni recherchée ;
* les **programmes Rust** ne passent pas par l'horloge virtuelle ;
* un échantillon de graines ne prouve pas l'absence d'une autre course, plus rare : comparer avec
  `batch.divergence` avant de s'appuyer sur une répétition exacte ;
* `net_saturated` divergeait jusqu'au commit `8f44aac` compris : le délai `settimeout` des sockets UDP suivait le temps
  mural, et le récepteur des balises envoyait ses rapports (qui pilotent le débit adaptatif) à des instants dépendant
  de la machine. Le shim compte désormais ce délai en temps virtuel.

### Limites restantes

1. **LLVMpipe** : rendu non reproductible (deux variantes d'images pour une même scène) ; ≈ 10 fois le CPU du Mac avec
   GPU ; inutilisable en temps réel.
2. **Programmes Rust** : ils restent en temps réel, l'horloge virtuelle ne les couvre pas.
3. **Performances sur un serveur Linux physique** : **non mesurées**. Les chiffres Linux viennent d'une VM Docker arm64
   sur le même Mac ; ni serveur physique, ni x86_64 natif, ni GPU NVIDIA.
4. Journaux de décision des PAMI et de la station non identiques à 4 workers, à trace physique identique.

## 5. Lanceur de campagnes (`batch/`)

```bash
python -m batch.campaign list  batch/campaigns/pami-validation.json
python -m batch.campaign run   batch/campaigns/pami-validation.json --out results/x --workers 4
python -m batch.campaign run   ... --resume [--retry-failed]     # reprend une campagne interrompue
python -m batch.campaign report results/x
python -m batch.analyze compare results/a results/b --md comparaison.md
```

Fichier de campagne (JSON) : `strategies` (programmes des deux équipes, PAMI, station), `scenarios` (surcharges de
configuration : radio, dynamique, lidar…), `profiles` (section 3), `seeds`, `repeats`, `limits`. Chaque combinaison
produit une tâche `scénario__stratégie__profil__seed__répétition`.

Balises : une section `beacons` (campagne ou stratégie, surchargée par le scénario) reçoit par match ses ports caméra
et radio, son répertoire et une graine radio dérivée de la graine du match (voir `batch/campaigns/distributed.json`).
`builder` permet de réutiliser le constructeur de configuration d'un banc existant (`batch/campaigns/final-match.json`).
`python -m batch.scaling` écrit une campagne par nombre de workers.

Isolation par match : bloc de 64 ports par worker (`--port-base`, défaut 20000), répertoire propre
(`matches/<tâche>/`), jetons et nonces uniques par lancement (déjà fournis par `match_supervisor.py`), variable
`MATRIX_RUN_ID`, sessions de processus séparées. Les SDK Python et Rust lisent `MATRIX_COMMAND_PORT` /
`MATRIX_CAMERA_PORT` (seulement si `MATRIX_TEAM` correspond), donc les programmes des équipes n'ont pas besoin de
connaître leurs ports.

Robustesse : timeouts (démarrage, match), limite RSS, affinité CPU et `nice` optionnels, arbre de processus tué à la
fin + balayage des orphelins, SIGINT/SIGTERM → arrêt propre (code 130) et reprise. Sorties par match :
`result.json`, `physics_trace.jsonl.gz`, `tick_log.jsonl.gz` (si demandé), `resources.jsonl`, journaux des contrôleurs, `perf.jsonl` ; au niveau campagne :
`results.jsonl`, `campaign.json` (environnement, commit, charge machine). Vidéo/enregistrement : désactivés par défaut.

Mesures par match : CPU (utilisateur+système des enfants), RSS crête, GPU (`nvidia-smi` ou `ioreg` macOS), durée
murale, temps simulé/mural, empreintes de trace physique et de chronologie de décision (champs muraux exclus).

## 6. Déploiement serveur

`docker/Dockerfile` : Ubuntu 24.04, Xvfb, Mesa llvmpipe, Godot 4.7.1 vérifié par SHA-512 **à fournir** au build
(`GODOT_SHA512_AMD64/ARM64`), venv figé (`docker/requirements.lock`), projet importé une fois, utilisateur non root,
`tini`. Entrée : `docker/entrypoint.sh` (`RENDER_MODE=cpu|display|none`).

```bash
docker build -f docker/Dockerfile \
  --build-arg GODOT_SHA512_AMD64=<somme> --build-arg GODOT_SHA512_ARM64=<somme> -t eurobot-sim-batch .
docker run --rm -v "$PWD/runs:/runs" -e RENDER_MODE=cpu -e LP_NUM_THREADS=2 eurobot-sim-batch \
  run batch/campaigns/pami-validation.json --out /runs/x --workers 4
```

**Statut : construit et exécuté en arm64** dans la VM Linux de Docker Desktop (Mesa 25.2.8 llvmpipe, sans GPU). Les
sommes SHA-512 de Godot 4.7.1 sont figées dans `docker/godot.sha512`. La variante amd64 native, un serveur physique et le
chemin GPU (`RENDER_MODE=display`) n'ont **pas** été testés. Avec llvmpipe, garder `workers × LP_NUM_THREADS ≤ CPU`, ne
pas utiliser le temps réel (le simulateur n'y atteint que 0,18 fois le temps réel) et allonger `match_timeout_wall_s`.

## 7. Leviers de coût

| Levier | Statut |
|---|---|
| Rendu des caméras aux seuls instants planifiés | déjà en place ; coût mesuré dans `perf.jsonl` |
| Pas de vue principale (`render_main: false`) | mesuré (benchmark) |
| Mode sans caméra (`headless`) | mesuré (benchmark) |
| Enregistrement/vidéo seulement sur demande | désactivé par défaut |
| Résolution/fréquence réduites (`sensor_overlay`) | profil étiqueté `fidelity`, comparé à la référence (benchmark) |
| Limite de threads des contrôleurs | profil `controller_threads` |
| Transport d'image par mémoire partagée, moins de copies/encodages | **non implémenté** (seul le coût d'encodage et de dessin est mesuré) |

## 8. Tests

```bash
.venv/bin/python -m unittest tests.python.test_batch_spec tests.python.test_batch_vclock tests.python.test_batch_divergence
RUN_GODOT_INTEGRATION=1 .venv/bin/python -m unittest tests.python.test_batch_integration   # lance Godot
```

`test_batch_vclock` couvre le protocole d'horloge, le déterminisme de l'ordre des threads réveillés au même instant,
les `join` virtuels et l'absence de pas forcé. `test_batch_spec` couvre l'expansion des campagnes, les ports par worker
et la validation. `test_batch_integration` (lance Godot, exécuté à part) couvre isolation parallèle, reproductibilité,
timeout/kill, interruption et reprise.

## 9. Ce qui n'a pas été fait

* GPU Linux, amd64 natif et serveur Linux physique non mesurés.
* Reproductibilité exacte au-delà des configurations de 4.5.
* Horloge virtuelle pour programmes Rust.
* Transport d'image par mémoire partagée.
* Aucune stratégie de match n'a été modifiée.

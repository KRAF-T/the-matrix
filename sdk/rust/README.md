# SDK Rust pour le simulateur de match

Crate `match_sdk` : la même interface que le paquet Python `match_sdk`, avec le même protocole réseau. Un
programme Rust et un programme Python peuvent jouer l'un contre l'autre dans un même match. La SDK Python reste
la référence. Ce crate n'en remplace aucune partie.

Dépendances : `serde` et `serde_json` uniquement. Rust 1.82 ou plus récent.

## Lancer le starter Rust

Depuis la racine du dépôt :

```sh
cargo build --release --manifest-path sdk/rust/Cargo.toml --examples
python3 match_supervisor.py sdk/rust/supervisor-mixed.json   # jaune Python contre bleu Rust
python3 match_supervisor.py sdk/rust/supervisor-rust.json    # deux programmes Rust
```

Il faut compiler avant de lancer le superviseur : il attend que les deux programmes soient prêts en 30 s, ce
qui ne laisse pas le temps à une première compilation.

À la main, dans trois terminaux :

```sh
godot --path . -- --sensor-foundations --dual-robot --clean
sdk/rust/target/release/examples/match_starter --team yellow
python3 -m examples.match_starter.main --team blue
```

`match_starter` est la traduction ligne à ligne de `examples/match_starter/main.py`. Il fait les mêmes
vérifications, avec les mêmes seuils, et sort avec le code 1 si l'une échoue.

## Écrire un programme

Dans le `Cargo.toml` de ton programme :

```toml
[dependencies]
match_sdk = { path = "../sdk/rust" }   # chemin relatif vers ce dossier
```

```rust
use match_sdk::{GripperCommand, MatchRobot, Options, Team};
use std::time::Duration;

fn main() -> match_sdk::Result<()> {
    // Équipe, ports et jeton fournis par le superviseur (MATRIX_TEAM, MATRIX_COMMAND_PORT, ...).
    let robot = MatchRobot::from_env()?;
    // ou : MatchRobot::connect(Team::Yellow, Options::default())?
    let sensors = robot.start_sensors()?;
    robot.ready()?;
    robot.wait_started(Duration::from_secs(60), Duration::from_millis(50))?;

    robot.gripper(GripperCommand::Level3)?;
    loop {
        let status = robot.status()?;
        if status.remaining_s() < 1.0 { break; }
        if let Some(scan) = sensors.latest_lidar() { /* évitement */ }
        if let Some(frame) = sensors.latest_camera("robot") { /* frame.image : JPEG */ }
        robot.drive(0.2, 0.0, 0.0)?;           // à renouveler avant 0,5 s simulée
        std::thread::sleep(Duration::from_millis(50));
    }
    robot.stop()?;
    Ok(())
}   // la fermeture du robot (drop) envoie aussi stop
```

Sous « programme connecté », le tableau de bord affiche ce que le programme dit de lui-même :
`nom · Rust · v version · par auteur`. Pour le renseigner :
`Options { program: ProgramInfo::new("mon_robot", "1.2", "Équipe X"), ..Options::from_env()? }`. Un champ vide
prend la valeur de `MATRIX_PROGRAM_NAME`, `MATRIX_PROGRAM_VERSION` ou `MATRIX_PROGRAM_AUTHOR`. Dans un fichier du
superviseur, ces variables se fixent par équipe avec `"yellow_program"` et `"blue_program"`. Faute de valeur, le
nom est celui de l'exécutable et les autres champs restent vides.

## Correspondance avec la SDK Python

| Python | Rust |
|---|---|
| `MatchRobot(team, command_port=..., token=...)` | `MatchRobot::connect(Team::Yellow, Options { command_port: Some(..), .. })` |
| variables `MATRIX_*` lues par le starter | `MatchRobot::from_env()`, `Options::from_env()` |
| `robot.ready()`, `status()`, `wait_started(timeout)` | mêmes noms. `wait_started` prend deux `Duration` |
| `drive(forward=, right=, turn=)` | `drive(forward, right, turn)` |
| `set_wheels(...)`, `stop()` | mêmes noms |
| `gripper('level3')` | `gripper(GripperCommand::Level3)`. Une commande inconnue est refusée à la compilation |
| `status.remaining_s` | `status.remaining_s()` |
| `start_sensors()` → `SensorCache` | `start_sensors()` → `&SensorCache` |
| `cache.latest('imu')` | `cache.latest("imu")` (`Arc<Measurement>`) ou `cache.latest_imu()` |
| `age_s`, `rate_hz`, `dropped`, `is_stale`, `count`, `latency_s`, `check` | mêmes noms |
| `measurements()` (générateur) | `measurements()?` : itérateur de `Result<Measurement>` |
| `configuration`, `inventory()`, `camera_calibrations`, `marker_id` | mêmes noms (méthodes) |
| `clock_offset()` | `clock_offset(8)`, dans l'horloge `match_sdk::timing::monotonic_s()` |
| `team_to_world`, `team_yaw_to_world`, ... | mêmes fonctions, avec `Team` |
| `LabRobot` | `LabRobot::connect(29991, timeout)` |
| exceptions | `match_sdk::Error` : `Io`, `Protocol`, `Simulator`, `InvalidArgument`, `Timeout`, `SensorFeed` |

Les garde-fous sont les mêmes que dans la SDK Python :
- refus de toute réponse contenant `odometry` (la vérité terrain) ;
- contrôle de l'identité de chaque échantillon (`session_id`, `match_session_id`, `owner_id`) ;
- lignes JSON limitées à 16 Mo, `TCP_NODELAY` activé (`MATRIX_TCP_NODELAY=0` le désactive) ;
- authentification par `MATRIX_ROBOT_TOKEN` ;
- reconnexion automatique du flux caméra ;
- file de 8 groupes d'images, qui jette les plus anciens si le programme lit trop lentement.

Images : `CameraFrame::image` contient le JPEG brut. Pour le décoder, utilise le crate `image` ou `zune-jpeg`,
ou `opencv` si tu as besoin d'ArUco. Le crate `opencv` demande OpenCV et libclang installés sur la machine.

## Vision ArUco (feature `vision`)

Le module `match_sdk::vision` est le portage de `autonomy/vision.py`. Il s'appuie sur les mêmes appels
OpenCV, via le crate `opencv` :
- décodage JPEG en niveaux de gris ;
- détection `DICT_4X4_50` avec affinage sous-pixel des coins (`CORNER_REFINE_SUBPIX`) ;
- `solvePnPGeneric(IPPE_SQUARE)`, qui garde les deux solutions du marqueur carré.

Il reprend aussi toute la logique géométrique : `stone_hypotheses` (faces `Side`, `Top`, `Ambiguous`, niveau),
`group_columns`, `robust_stone_estimate`, `BeaconLocalizer` et `view_obstructed`. Les seuils par défaut sont
ceux du Python, mais les fonctions Rust les prennent tous en arguments explicites.

Le module est optionnel : sans la feature, la SDK de base ne dépend toujours que de `serde`. Avec elle, il faut
OpenCV 4.7+ ou 5.x et libclang sur la machine :

```sh
brew install opencv                      # macOS ; libclang vient des Command Line Tools
cargo build --manifest-path sdk/rust/Cargo.toml --features vision
```

```rust
use match_sdk::vision::{self, MarkerDetector, STONE_MARKER_ID, STONE_MARKER_SIZE_M};
use std::collections::HashMap;

let mut detector = MarkerDetector::new()?;
let sizes = HashMap::from([(STONE_MARKER_ID, STONE_MARKER_SIZE_M)]);
if let Some(frame) = sensors.latest_camera("robot") {
    let calibration = &robot.camera_calibrations()["robot"];
    let gray = detector.decode(&frame.image)?;
    for detection in detector.detect(&gray, calibration, &sizes)? {
        if let Some(stone) = vision::stone_hypotheses(&detection, calibration, "robot",
                                                      frame.metadata.acquisition_time_s, 2.0, 1.5, None)? {
            // stone.center (repère robot_base), stone.face, stone.level, stone.long_axis_yaw
        }
    }
}
```

**Équivalence avec Python, vérifiée :**
- 140 images du simulateur (caméras `lateral` et `robot`, 399 marqueurs) : mêmes détections, coins à moins de
  5×10⁻⁷ px, poses à 10⁻¹⁰ m, mêmes décisions sur les pierres. Le Rust tournait sur OpenCV 5.1 et le Python
  sur OpenCV 4.14 (venv).
- 320 détections synthétiques : couvrent les paires ambiguës, les faces obliques, les rejets par
  reprojection, les acceptations et rejets de la balise, et le regroupement en colonnes. Résultats identiques
  à 10⁻⁹ près.

Pour refaire la comparaison sur d'autres images (un dossier avec `calibrations.json` et des fichiers
`<camera>_<sequence>.jpg`) :

```sh
.venv/bin/python sdk/rust/tests/vision_reference.py <dossier> python.json
cargo run --release --manifest-path sdk/rust/Cargo.toml --features vision --example vision_compare -- <dossier> > rust.json
python3 sdk/rust/tests/vision_compare.py python.json rust.json
```

Ce qui n'est pas porté :
- les dessins et la vidéo de `autonomy/visualize.py` ;
- `projectPoints` de `team_station/perception.py` ;
- la variante de `perception_match/camera.py`.

Le chemin OpenCV 4.x (`calib3d`) compile par macro conditionnelle, mais seul OpenCV 5.1 a été testé ici.

## Match autonome « pile entière » (`examples/stack_match/`)

Portage en Rust du programme de match Python `autonomy.program` avec la stratégie `autonomy/stack_match.py`. C'est
la stratégie à 42 points : le robot prend chaque pile de carrière par la pierre du bas, la porte entière et monte un
mur par trajet. Le portage reprend l'odométrie mecanum, le cap gyro, l'estimateur, le LiDAR (obstacles et balises
fixes), le contrôleur de pose, le planificateur A\*, le séquenceur de pince et la machine à états. Il lit les mêmes
fichiers de configuration que Python (`autonomy/configs/*.json`, avec `extends`).

```sh
cargo build --release --manifest-path sdk/rust/Cargo.toml --features vision --example stack_match
sdk/rust/target/release/examples/stack_match --team yellow --config autonomy/configs/stack_fast.json \
    [--log run.jsonl] [--metrics metrics.json]
```

Dans un fichier du superviseur, remplacez la commande Python par
`["sdk/rust/target/release/examples/stack_match", "--config", "autonomy/configs/stack_fast.json"]`.

Les trois couches Python (`MatchStrategy` → `FullMatchStrategy` → `StackMatchStrategy`) sont fusionnées en un seul
type, `StackStrategy`. Chaque méthode redéfinie garde la version de la couche inférieure sous un nom à part
(`base_goto`/`full_goto`/`goto`, `base_fail`/`fail`…), dans le même ordre d'appel. `--print-plan` affiche le plan, les
poses de prise et de dépose et des routes A\* d'essai. Ces données correspondent bit pour bit à celles de Python.
Attention : `numpy.arange` calcule ses valeurs par FMA, et `geometry::np_arange` le reproduit. Un écart d'un ulp sur
la grille suffit à ouvrir ou fermer un passage d'une case.

Ce qui n'est pas porté : la politique de prise `jaw_and_vision` (seule `simulated_holding` est acceptée), l'injection
de défauts (`faults`), l'enregistrement SQLite des capteurs et les stratégies expérimentales de `hardware_lab/`.

## Tests

```sh
cargo test --manifest-path sdk/rust/Cargo.toml                     # SDK de base
cargo test --manifest-path sdk/rust/Cargo.toml --features vision   # + vision, demande OpenCV
```

Les tests n'ont pas besoin de Godot. Un faux simulateur TCP rejoue des réponses capturées sur le vrai, et la
vision est comparée aux sorties Python enregistrées (`tests/fixtures/`). Le test de bout en bout est le match
mixte lancé avec `supervisor-mixed.json`.

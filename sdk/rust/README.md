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

## Tests

```sh
cargo test --manifest-path sdk/rust/Cargo.toml
```

Les tests n'ont pas besoin de Godot. Un faux simulateur TCP rejoue des réponses capturées sur le vrai
(`tests/fixtures/`). Le test de bout en bout est le match mixte lancé avec `supervisor-mixed.json`.

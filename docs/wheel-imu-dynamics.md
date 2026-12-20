# Wheel and IMU dynamics

In sensor-foundations mode, `--dynamics-profile=ideal|nominal|stress` selects `dynamics_profiles.json` (default: ideal). Entries are provisional engineering assumptions, **not measured hardware properties**. Override individual keys with `simulation.dynamics_overrides` in `sensor_config.json`; `random_seed` may be specified separately under `encoder` and `imu` overrides. The existing encoder resolution setting applies to all profiles. Legacy modes retain their existing behavior.

The motor model delays commands, limits acceleration/deceleration and maximum wheel speed, and applies per-motor gain. Actual angular velocity is integrated into wheel rotation independently of chassis displacement. Per-wheel radius and traction factors feed the existing mecanum inverse; longitudinal, lateral, and yaw slip factors then scale the resulting body velocity. Collision handling still constrains that velocity through the existing scene physics. A configured blockage can spin or stall the wheels. Payload reduces motor acceleration by an assumed factor. This is a kinematic approximation, not a force, contact, roller, inertia, or load transfer model. `surface_zones` is an ordered list of world-axis rectangles, `{"bounds_xz": [xmin, xmax, zmin, zmax], "traction": 0.35}`; each wheel contact samples its own zone and later zones override earlier ones. The default outside zones is 1.0. The coefficient multiplies the individual wheel traction. These are explicit scenario regions, not material detection or a measured friction law.

Collision stall is enabled by `collision_stall_delay_s`; ideal leaves it disabled while nominal/stress use provisional delays. When progress along a requested translation is below `collision_blocked_fraction` (default 0.5), or rotation is entirely blocked, the obstruction timer advances. After the delay the model latches a stall, decelerates at `collision_stall_rate_rad_s2`, and suppresses chassis motion. Release the command or reverse a wheel command to clear the latch. This prevents contact-margin jitter but deliberately does not model torque, current, individual wheel contact forces, or automatic restart when an obstacle disappears. A glancing impact can still slide; choosing the threshold and delay requires calibration.

Encoders round cumulative wheel angle to ticks after per-wheel calibration and optional noise. Dropped samples do not reset cumulative rotation; latency delays delivery while preserving acquisition time. The IMU continues to differentiate the actual mounted chassis transform, including mount lever arm and gravity. Bias, random walk (standard deviation per square root second), scale, noise (per physics step), vibration, quantization and saturation are applied in sensor axes. Seeded generators make repeat runs reproducible at the same tick rate. Evaluation responses expose wheel states, traction parameters and actual chassis velocity; ordinary sensor responses do not. In sustained constant-velocity slip, specific force and gyro can be identical to no-slip motion, so IMU alone cannot directly establish displacement error.

Examples of optional override keys: `encoder.calibration_scale`, `noise_ticks`, `drop_probability`, `latency_s`; `imu.gyro_bias`, `accel_bias`, `gyro_scale`, `accel_scale`, `gyro_noise`, `accel_noise`, `gyro_walk`, `accel_walk`, `gyro_quantization`, `accel_quantization`, `gyro_saturation`, `accel_saturation`, `gyro_vibration`, `accel_vibration`, `vibration_hz`, and `latency_s`. All quantities use radians, metres and seconds. `drivetrain.blocked` and `stall_when_blocked` are scenario controls.

The model is not a validated hardware model. See [the validation report](dynamics-validation.md) for scenario commands, results, figures, and limits.

## Rev D force model (`revd` profile)

`--dynamics-profile=revd`, or `"dynamics_profile": "revd"` in the configuration, replaces the kinematic approximation with a force model of the Rev D Mecanum chassis described in the team dossier (`docs/Dossier_equipe_RevD_2026-12-09_v1.1.pdf` at the CDR_STL root). Use it with [examples/configs/revd.json](../examples/configs/revd.json), which also sets the Rev D geometry: 60 mm wheels, and an estimated 220 mm wheelbase and 250 mm track.

```sh
godot --path . -- --sensor-foundations --sensor-config=res://examples/configs/revd.json
```

[revd_drivetrain.gd](../revd_drivetrain.gd) keeps the `drivetrain.gd` interface. Inside each physics tick it runs 0.25 ms substeps of the chain below:

- the chassis controller: body-velocity ramp (2.5 m/s², 12 rad/s²), desaturation, 1 ms CAN delay;
- four speed loops at 1 kHz on a quantized 14-bit motor encoder, with the phase current limited to 4 A;
- GL30 KV290 motors, using a linear electrical model with R = 2.11 Ω deduced from the dossier's 1990 rpm / 0.08 N·m operating point at 12 V, and capped by the battery voltage;
- the 20/80 belt with 95 % efficiency;
- rollers at 45° that pass force only along their axis, up to μN, so each wheel can push forward with at most μN/√2;
- a rigid base with load transfer.

`surface_traction` multiplies μ per wheel. After collision resolution, the arena passes the achieved body velocity back through `observe_body_velocity()`. Against an obstacle, the rollers then slip and the current drops to what friction requires. The model has no stall latch.

Mass (6 kg), centre-of-gravity height, roller friction (0.6), rolling losses, loop tuning and delays are estimates. Their provenance and the Python reference model are in `../chassis-revd-sim`. Commands are still limited by `ROBOT_SPEED` (0.35 m/s) and `ROBOT_TURN_RATE`, although the Rev D base can go faster. Tests: `tests/revd_drivetrain.gd` (model alone) and `tests/revd_integration.gd` (arena with the `revd.json` fixture).

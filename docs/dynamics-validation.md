# Wheel and IMU dynamics validation

These are simulation experiments, not hardware measurements. Godot 4.7.1, 120 Hz physics, seed 0, 1.5 s per scenario; nominal and stress parameters are provisional assumptions in `dynamics_profiles.json`. The scenario runner uses the actual arena, collision resolution, drivetrain, encoder scheduler and IMU. It disables unrelated stone/opponent collisions. The payload case attaches a frozen scene stone to the gripper at a fixed transform; grasp acquisition is covered by the separate gripper tests. Square is four timed translations, not a closed-loop controller. For the border case motor gain, radius and traction are set equal to isolate a head-on impact; all profiles use a 0.12 s collision-stall delay for that case. Reduced traction, lateral slip, one-wheel loss and blockage explicitly override the selected profile, including Ideal.

## Results

Position error is the distance between final chassis position and cumulative encoder odometry, using nominal radius/geometry and received cumulative ticks (including delivery latency). Heading error is the absolute wrapped angle difference. Sensor RMSE uses each distinct IMU sample's **acquisition time** and the corresponding actual chassis acceleration or yaw rate. Pose differentiation uses the same fixed-step discretization and the configured zero IMU lever arm. Full scenario values, including heading and IMU errors, are in [summary.json](../validation/results/dynamics/summary.json).

| Scenario | Ideal position error (m) | Nominal (m) | Stress (m) |
|---|---:|---:|---:|
| Straight acceleration and braking | 0.0001 | 0.0074 | 0.0669 |
| Lateral | 0.0000 | 0.0188 | 0.1477 |
| Rotation | 0.0000 | 0.0007 | 0.0184 |
| Combined | 0.0002 | 0.0087 | 0.0899 |
| Square | 0.0000 | 0.0029 | 0.0141 |
| Reduced traction | 0.2218 | 0.2135 | 0.2265 |
| Sustained lateral slip | 0.2218 | 0.2113 | 0.2150 |
| One wheel traction loss | 0.1387 | 0.1285 | 0.1078 |
| Border and stall | 0.0272 | 0.0269 | 0.0265 |
| Spinning-wheel blockage | 0.3412 | 0.3236 | 0.2936 |
| Traction recovery | 0.1109 | 0.1072 | 0.1594 |
| Stone payload | 0.0000 | 0.0090 | 0.1031 |

For the 1.5 s pure rotation, heading error was 0.0005, 0.0419 and 0.4126 rad for ideal, nominal and stress respectively. For straight acceleration/braking, forward IMU acceleration RMSE was approximately 0.000, 0.029 and 0.146 m/s², and yaw-rate RMSE 0.0000, 0.0024 and 0.0237 rad/s. These include the configured biases and noise. In the ideal sustained lateral-slip case wheel speed matches ideal no-slip lateral motion, while chassis displacement falls from 0.341 m to 0.119 m. Once velocity is steady, both ideal IMUs see gravity and approximately zero horizontal acceleration and yaw rate: an IMU alone cannot directly infer the missing displacement. During acceleration, braking and collision, the IMU does observe actual chassis acceleration, which can disagree with wheel-inferred motion.

The stress run was repeated with the same seed: all 2,340 physical-state and sensor-value records matched exactly; wall-clock acquisition timestamps and session IDs are intentionally excluded. The new small-angle gyro test also checks 1 rad/s yaw at 120 Hz. Ideal straight and combined errors above are below 0.2 mm and 0.001 rad in these short runs, with encoder quantization and numerical integration still present.

![Actual and encoder trajectories](../validation/results/dynamics/trajectories.png)

![Stress profile time series](../validation/results/dynamics/stress-straight-timeseries.png)

A headless synthetic loop benchmark of 1,200 manually invoked physics ticks measured 131.1 µs/tick for legacy match mode, 155.7 µs/tick for ideal sensor mode, and 172.1 µs/tick for stress sensor mode on this machine (about +19% and +31%). The legacy baseline omits the entire sensor-foundations path, so this is not isolated dynamics overhead. The benchmark does not include normal renderer, network clients, or engine physics scheduling; timings are illustrative, not a real-time guarantee. A separate 100,000-iteration drivetrain microbenchmark measured 0.223 µs per legacy kinematic call and 3.660 µs per stress drivetrain update.

## Reproduction

Run from the repository root with Godot 4 and free local ports. Replace the port numbers if needed. The `repeat` run uses stress with the same seed. The plotting script requires Python and Matplotlib.

```sh
for profile in ideal nominal stress repeat; do
  selected="$profile"
  [ "$profile" = repeat ] && selected=stress
  WHEEL_PROFILE="$profile" godot --headless --log-file /tmp/dynamics-$profile.log --path . \
    --script res://validation/dynamics_scenarios.gd -- --sensor-foundations --evaluation \
    --dynamics-profile="$selected" --match-port=18770 --stream-port=18769
done
python3 validation/check_dynamics.py
python3 validation/analyze_dynamics.py
godot --headless --log-file /tmp/dynamics-benchmark.log --path . --script res://validation/dynamics_benchmark.gd
```

The runner writes raw per-step JSON to `/tmp/wheel-scenarios-{profile}.json`; the analyzer writes the summary and figures under `validation/results/dynamics`. `validation/scene_benchmark.gd` can be launched with `--match` for legacy or `--sensor-foundations --dynamics-profile=ideal|stress` for sensor mode, plus separate `--match-port` and `--stream-port` arguments. Scenario data is ground truth and is generated only by the evaluation-enabled test runner; it is not exposed as IMU data.

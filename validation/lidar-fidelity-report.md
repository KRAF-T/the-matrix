# LiDAR fidelity validation

The deterministic `tests/lidar_fidelity.gd` scenario uses a 2 m wide opaque wall at 1 m, a 120 Hz step, 10 Hz rotation and 4,500 nominal samples/s. It records ideal, degraded, translating-robot and moving-obstacle scans in `results/lidar-fidelity-scans.json`. `plot_lidar.py` renders [the representative scans](results/lidar-fidelity-scans.svg). Points are plotted in their respective sensor frames without motion compensation.

With seed 42, the ideal scan contained 117 valid returns in 450 rays. The degraded scan had 82, of which 73 overlapped ideal hit angles; nine returns fell on ideal miss angles. Of the 73 overlaps, 71 had absolute distance error below 0.2 m, with mean 0.0274 m and maximum 0.0804 m; the other two include large spurious returns. The 0.2 m threshold is a reporting filter, not an asserted sensor specification. The test deliberately adds a blind sector, 20% random missing probability, distance noise and 2% spurious probability, so these counts are scenario-specific rather than hardware estimates.

At index 449 the static range was 0.95009 m; both the translating robot and approaching wall produced 0.85008 m. The 0.10001 m change comes from moving the corresponding scene node between actual physics-boundary acquisitions. The test also checks rotation, seed reproducibility and low-versus-high mounting. `tests/lidar.gd` checks nearest-target occlusion, a thin mast, minimum range and an inclined beam. The headless integration check observes ten contiguous scans in approximately one simulated second with cameras disabled and checks ordered point offsets.

A headless 100-second match completed with 1,000 scans and all cameras disabled. An acquisition-only benchmark against the full scene (38 proxies, static poses) took 0.125 s for 4,500 rays and ten scans on this machine; it excludes physics, rendering and transport. `tests/lidar_benchmark.gd` reproduces the measurement.

The raw plots do not establish LD06 accuracy; the repeated and physics-driven checks below extend this initial scenario.

## Repeated measurements

Run `godot --headless --path . --script res://tests/lidar_statistics.gd -- --sensor-foundations` to regenerate [`results/lidar-statistics.json`](results/lidar-statistics.json). Each trial resets the RNG with a different integer seed; these results check this simulator and are not measurements of hardware. In 1,000 trials an oblique, 20 m wide box converts angle error into distance, from which the actual ray angle is reconstructed. For configured angular standard deviation 0.020 rad, the inferred error had mean 0.000740 rad, standard deviation 0.020132 rad, and maximum absolute error 0.065775 rad. For a face at 3.95 m, 0.008 m base distance noise (scaled by range) and 1 mm quantization, mean distance error was 0.000448 m and standard deviation 0.010428 m. Distance and angular effects were isolated in these measurements.

The table gives whole-scan detection rates for a centered 70 mm mast over 200 seeded scans per cell. A detection requires at least one valid return from the only target; spurious returns and angular noise are disabled for this experiment. Missing-return probability is 0.02 and range loss is 0.15. Reflectivity is the simulator's unitless probability multiplier. Centering the target on a beam is favorable: at 4 m and 8 m only one ideal beam intersects the mast, so different angular placement can reduce detection to zero.

| Range | Reflectivity 0.25 | Reflectivity 0.70 | Reflectivity 1.0 | Ideal intersecting rays |
| --- | ---: | ---: | ---: | ---: |
| 1 m | 73.5% | 100% | 100% | 5 |
| 4 m | 24.5% | 65.5% | 94.5% | 1 |
| 8 m | 23.5% | 64.0% | 89.0% | 1 |

The same JSON includes 1,000-trial per-ray return rates and the model's expected values. In an empty scene with a deliberately high 0.02 spurious probability per ray, 25 of 1,000 independently seeded first rays returned falsely; 200 full 450-ray scans contained 1,860 false points in total, with at least one false point in all 200 scans. These are point returns, not clustered object detections. No tracking or clustering algorithm is used.

With 8% rotation variation and a configured 50 ms delivery delay over three simulated seconds, 29 scans were delivered, with mean end-to-end scan period 0.1000 s, 419–488 points per scan, and observed delivery delay 50.0–58.33 ms. The range reflects 120 Hz physics-step quantization. One run cannot establish worst-case timing under load.

## Movement scenarios

`tests/lidar_physics_motion.gd` drives the actual physical chassis using the match controller, records its transform on each physics tick, and independently recasts each returned ray from its recorded acquisition pose. In this fixed-wall setup, maximum differences from a scan frozen at the first pose were 0.0423 m for translation and 0.1561 m for rotation; maximum agreement error with the corresponding recorded-pose recasts was below 0.00000006 m. The reference is the same box raycaster and therefore checks timing and pose association, not independent geometry accuracy. The controller does not use a LiDAR-based avoidance policy.

`tests/lidar_opponent_motion.gd` observes the simulator's moving opponent mast while its physical body follows its normal path. The sampled revolution contained six mast hits; the opponent moved 0.00318 m between its first and last acquisition steps, and the maximum recorded-pose recast error was below 0.00000006 m. `tests/lidar_fidelity.gd` additionally moves a 10 mm obstacle laterally at 0.3 m/s across a rearward beam: the moving obstacle returns at 0.95 m where the same obstacle held at its starting position is missed. This crossing fixture directly advances a scene node on each acquisition step; it is not an opponent dynamics model.

The tests cover simplified opaque box proxies and fixed target placements; they do not establish detector performance in arbitrary scenes or validate unmeasured LD06 noise. The physics-step timing and occlusion limitations remain as documented in [LiDAR fidelity](../docs/lidar-fidelity.md).

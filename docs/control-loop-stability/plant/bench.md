# Controller bench (simulated plant)

4608 runs: 8 maneuvers x 4 rates x 4 delay conditions x 2 estimate profiles x 3 drivetrain profiles x 3 seeds x 2 controllers.

Delay conditions: `ideal` {'jitter': 0.0, 'latency_s': 0.0, 'latency_jitter_s': 0.0, 'pose_age_s': 0.01}; `nominal` {'jitter': 0.2, 'latency_s': 0.01, 'latency_jitter_s': 0.005, 'pose_age_s': 0.025}; `laggy` {'jitter': 0.5, 'latency_s': 0.06, 'latency_jitter_s': 0.03, 'pose_age_s': 0.05}; `stalls` {'jitter': 0.3, 'latency_s': 0.02, 'latency_jitter_s': 0.01, 'pose_age_s': 0.03, 'stall_every_s': 1.5, 'stall_s': 0.25}

### By loop rate

| controller | rate_hz | converged | mean time (s) | reversals/run | max overshoot (mm) |
|---|---|---|---|---|---|
| legacy | 8 | 87 % | 3.95 | 2.5 | 587 |
| legacy | 15 | 91 % | 3.31 | 1.9 | 409 |
| legacy | 30 | 94 % | 3.10 | 2.0 | 404 |
| legacy | 60 | 93 % | 3.22 | 2.6 | 398 |
| new | 8 | 90 % | 3.63 | 0.2 | 255 |
| new | 15 | 92 % | 3.49 | 0.3 | 261 |
| new | 30 | 94 % | 3.12 | 0.3 | 280 |
| new | 60 | 95 % | 3.38 | 0.5 | 301 |

### By delay condition

| controller | timing | converged | mean time (s) | reversals/run | max overshoot (mm) |
|---|---|---|---|---|---|
| legacy | ideal | 94 % | 3.21 | 1.7 | 215 |
| legacy | laggy | 90 % | 3.55 | 2.9 | 392 |
| legacy | nominal | 92 % | 3.31 | 1.9 | 277 |
| legacy | stalls | 90 % | 3.50 | 2.5 | 587 |
| new | ideal | 94 % | 3.27 | 0.2 | 132 |
| new | laggy | 93 % | 3.41 | 0.4 | 192 |
| new | nominal | 92 % | 3.44 | 0.2 | 120 |
| new | stalls | 93 % | 3.49 | 0.5 | 301 |

### By maneuver

| controller | maneuver | converged | mean time (s) | reversals/run | max overshoot (mm) |
|---|---|---|---|---|---|
| legacy | drop_pose | 94 % | 4.01 | 1.1 | 24 |
| legacy | lateral | 100 % | 2.77 | 0.1 | 32 |
| legacy | long_position | 95 % | 3.78 | 3.0 | 523 |
| legacy | mecanum_combined | 98 % | 3.31 | 1.3 | 345 |
| legacy | precise_approach | 58 % | 6.52 | 8.1 | 23 |
| legacy | rotation | 100 % | 1.95 | 0.2 | 0 |
| legacy | short_position | 88 % | 2.00 | 0.0 | 27 |
| legacy | stack_transport | 97 % | 3.96 | 4.2 | 587 |
| new | drop_pose | 92 % | 4.18 | 0.1 | 23 |
| new | lateral | 100 % | 3.10 | 0.0 | 19 |
| new | long_position | 100 % | 3.19 | 0.2 | 261 |
| new | mecanum_combined | 100 % | 3.16 | 0.6 | 213 |
| new | precise_approach | 66 % | 6.90 | 0.3 | 23 |
| new | rotation | 100 % | 2.17 | 0.0 | 0 |
| new | short_position | 85 % | 2.06 | 0.0 | 27 |
| new | stack_transport | 98 % | 3.50 | 1.2 | 301 |

### By drivetrain profile

| controller | profile | converged | mean time (s) | reversals/run | max overshoot (mm) |
|---|---|---|---|---|---|
| legacy | nominal | 92 % | 3.15 | 2.1 | 492 |
| legacy | revd | 92 % | 3.28 | 2.3 | 523 |
| legacy | stress | 90 % | 3.74 | 2.3 | 587 |
| new | nominal | 93 % | 3.15 | 0.2 | 210 |
| new | revd | 93 % | 3.30 | 0.3 | 261 |
| new | stress | 92 % | 3.76 | 0.5 | 301 |

### By estimate profile

| controller | estimate | converged | mean time (s) | reversals/run | max overshoot (mm) |
|---|---|---|---|---|---|
| legacy | jumpy | 83 % | 3.63 | 2.7 | 587 |
| legacy | smooth | 99 % | 3.18 | 1.8 | 497 |
| new | jumpy | 86 % | 3.77 | 0.4 | 301 |
| new | smooth | 100 % | 3.09 | 0.3 | 272 |

### Plots

* [convergence_long_position_nominal.svg](convergence_long_position_nominal.svg)
* [trajectory_long_position_nominal.svg](trajectory_long_position_nominal.svg)
* [convergence_long_position_laggy.svg](convergence_long_position_laggy.svg)
* [trajectory_long_position_laggy.svg](trajectory_long_position_laggy.svg)
* [convergence_mecanum_combined_nominal.svg](convergence_mecanum_combined_nominal.svg)
* [trajectory_mecanum_combined_nominal.svg](trajectory_mecanum_combined_nominal.svg)
* [convergence_mecanum_combined_laggy.svg](convergence_mecanum_combined_laggy.svg)
* [trajectory_mecanum_combined_laggy.svg](trajectory_mecanum_combined_laggy.svg)
* [convergence_drop_pose_nominal.svg](convergence_drop_pose_nominal.svg)
* [trajectory_drop_pose_nominal.svg](trajectory_drop_pose_nominal.svg)
* [convergence_drop_pose_laggy.svg](convergence_drop_pose_laggy.svg)
* [trajectory_drop_pose_laggy.svg](trajectory_drop_pose_laggy.svg)
* [convergence_stack_transport_nominal.svg](convergence_stack_transport_nominal.svg)
* [trajectory_stack_transport_nominal.svg](trajectory_stack_transport_nominal.svg)
* [convergence_stack_transport_laggy.svg](convergence_stack_transport_laggy.svg)
* [trajectory_stack_transport_laggy.svg](trajectory_stack_transport_laggy.svg)
* [convergence_precise_approach_nominal.svg](convergence_precise_approach_nominal.svg)
* [trajectory_precise_approach_nominal.svg](trajectory_precise_approach_nominal.svg)
* [convergence_precise_approach_laggy.svg](convergence_precise_approach_laggy.svg)
* [trajectory_precise_approach_laggy.svg](trajectory_precise_approach_laggy.svg)

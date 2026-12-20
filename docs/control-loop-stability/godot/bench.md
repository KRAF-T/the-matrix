# Godot maneuver bench — after

| condition | team | loop Hz real/sim | bridge p95 ms | maneuvers | converged | reversals/maneuver | median error estimate→goal / truth→goal / truth→estimate (mm) | max overshoot (mm) | fps | sim/real |
|---|---|---|---|---|---|---|---|---|---|---|
| nominal_dual_15hz_laggy | yellow | 14.2/14.2 | async | 36 | 100 % | 0.11 | 2.7/12.9/12.2 | 83 | 274 | 1.00 |
| nominal_dual_15hz_laggy | blue | 14.0/14.0 | async | 35 | 100 % | 0.11 | 2.4/29.9/32.1 | 70 | 274 | 1.00 |
| nominal_dual_15hz_none | yellow | 14.2/14.2 | 11.0 | 37 | 100 % | 0.27 | 2.2/9.5/9.9 | 84 | 153 | 1.00 |
| nominal_dual_15hz_none | blue | 14.2/14.2 | 10.9 | 36 | 100 % | 0.19 | 2.6/28.2/26.9 | 61 | 153 | 1.00 |
| nominal_dual_30hz_laggy | yellow | 25.0/25.0 | async | 36 | 100 % | 0.22 | 2.8/10.4/10.2 | 98 | 235 | 1.00 |
| nominal_dual_30hz_laggy | blue | 24.9/24.9 | async | 36 | 100 % | 0.22 | 2.1/33.1/30.4 | 68 | 235 | 1.00 |
| nominal_dual_30hz_none | yellow | 26.8/26.8 | 15.4 | 37 | 100 % | 0.11 | 2.5/10.9/10.4 | 47 | 234 | 1.00 |
| nominal_dual_30hz_none | blue | 26.8/26.8 | 15.2 | 37 | 100 % | 0.00 | 3.4/29.9/30.4 | 41 | 234 | 1.00 |
| nominal_dual_60hz_laggy | yellow | 45.3/45.3 | async | 37 | 100 % | 0.22 | 2.3/10.2/10.1 | 80 | 273 | 1.00 |
| nominal_dual_60hz_laggy | blue | 45.3/45.3 | async | 37 | 100 % | 0.16 | 3.1/33.7/32.6 | 61 | 273 | 1.00 |
| nominal_dual_60hz_none | yellow | 47.4/47.4 | 11.8 | 37 | 100 % | 0.14 | 2.9/10.1/12.1 | 37 | 233 | 1.00 |
| nominal_dual_60hz_none | blue | 47.1/47.1 | 11.5 | 37 | 100 % | 0.00 | 3.4/30.2/33.3 | 34 | 233 | 1.00 |
| nominal_dual_8hz_laggy | yellow | 7.8/7.8 | async | 34 | 100 % | 0.32 | 2.3/23.7/22.3 | 89 | 82 | 1.01 |
| nominal_dual_8hz_laggy | blue | 7.6/7.6 | async | 31 | 100 % | 0.29 | 2.7/24.7/25.1 | 130 | 82 | 1.01 |
| nominal_dual_8hz_none | yellow | 7.7/7.8 | 11.1 | 36 | 100 % | 0.08 | 1.9/8.2/8.3 | 61 | 283 | 1.00 |
| nominal_dual_8hz_none | blue | 7.8/7.8 | 10.2 | 36 | 100 % | 0.06 | 2.8/39.1/38.3 | 50 | 283 | 1.00 |
| nominal_idle_15hz_laggy | yellow | 13.7/13.7 | async | 37 | 100 % | 0.22 | 2.1/12.4/12.2 | 100 | 361 | 1.00 |
| nominal_idle_15hz_none | yellow | 13.6/13.6 | 6.8 | 36 | 100 % | 0.22 | 2.2/12.3/11.8 | 75 | 373 | 1.00 |
| nominal_idle_30hz_laggy | yellow | 25.1/25.1 | async | 34 | 100 % | 0.12 | 2.9/10.5/8.9 | 84 | 377 | 1.00 |
| nominal_idle_30hz_none | yellow | 24.9/24.9 | 6.7 | 37 | 100 % | 0.11 | 2.7/11.5/12.2 | 93 | 375 | 1.00 |
| nominal_idle_60hz_laggy | yellow | 48.4/48.4 | async | 36 | 100 % | 0.19 | 2.5/18.3/17.9 | 86 | 384 | 1.00 |
| nominal_idle_60hz_none | yellow | 46.2/46.2 | 6.8 | 37 | 100 % | 0.08 | 3.2/13.1/12.5 | 28 | 390 | 1.00 |
| nominal_idle_8hz_laggy | yellow | 7.6/7.6 | async | 36 | 100 % | 0.19 | 2.5/25.3/24.2 | 58 | 391 | 1.00 |
| nominal_idle_8hz_none | yellow | 7.6/7.6 | 7.1 | 37 | 100 % | 0.08 | 2.2/8.5/7.7 | 46 | 366 | 1.00 |
| stress_dual_30hz_laggy | yellow | 25.5/25.5 | async | 12 | 100 % | 0.33 | 3.2/163.0/164.9 | 26 | 239 | 1.00 |
| stress_dual_30hz_laggy | blue | 25.4/25.4 | async | 11 | 91 % | 0.82 | 2.6/92.5/92.6 | 0 | 239 | 1.00 |
| stress_dual_30hz_none | yellow | 26.9/26.9 | 13.2 | 12 | 100 % | 0.25 | 2.7/170.7/167.9 | 13 | 264 | 1.00 |
| stress_dual_30hz_none | blue | 26.8/26.8 | 12.3 | 4 | 75 % | 1.00 | 3.0/67.5/67.2 | 0 | 264 | 1.00 |

## By maneuver

| maneuver | n | converged | mean time (s) | reversals | median error estimate→goal / truth→goal / truth→estimate (mm) | tolerance (mm) |
|---|---|---|---|---|---|---|
| short_position | 126 | 100 % | 1.03 | 0.00 | 2.3/7.6/7.4 | 4 |
| long_position | 126 | 100 % | 1.91 | 0.19 | 3.4/14.3/14.5 | 10 |
| lateral | 124 | 98 % | 4.02 | 0.03 | 5.9/25.9/24.0 | 10 |
| rotation | 122 | 100 % | 1.88 | 0.20 | 2.9/22.9/23.1 | 10 |
| mecanum_combined | 110 | 100 % | 3.08 | 0.05 | 3.4/17.5/17.4 | 10 |
| precise_approach | 99 | 100 % | 5.01 | 0.64 | 0.6/12.1/12.5 | 1.5 |
| drop_pose | 99 | 100 % | 2.91 | 0.09 | 1.6/10.3/9.9 | 4 |
| carry_profile | 98 | 100 % | 1.47 | 0.23 | 2.9/12.7/10.5 | 6 |

## Paths (selection; all conditions: `godot_bench analyse --label after --plots`)

* [godot_path_nominal_dual_30hz_none_blue.svg](godot_path_nominal_dual_30hz_none_blue.svg)
* [godot_path_nominal_dual_30hz_none_yellow.svg](godot_path_nominal_dual_30hz_none_yellow.svg)
* [godot_path_nominal_dual_8hz_laggy_blue.svg](godot_path_nominal_dual_8hz_laggy_blue.svg)
* [godot_path_nominal_dual_8hz_laggy_yellow.svg](godot_path_nominal_dual_8hz_laggy_yellow.svg)
* [godot_path_stress_dual_30hz_none_blue.svg](godot_path_stress_dual_30hz_none_blue.svg)
* [godot_path_stress_dual_30hz_none_yellow.svg](godot_path_stress_dual_30hz_none_yellow.svg)

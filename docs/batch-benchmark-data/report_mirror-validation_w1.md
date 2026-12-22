# Campaign results/mirror-validation/w1

Godot 4.7.1.stable.official.a13da4feb, Python 3.12.13, macOS-27.2.1-arm64-arm-64bit (12 CPUs), commit 301e7a4902 (modified tree)

## Results
| scenario | strategy | profile | n ok / n | yellow mean ± sd [min–max] | blue mean ± sd | wall s (mean ± sd) | sim/wall | CPU-s / match | peak RSS MB |
|---|---|---|---|---|---|---|---|---|---|
| nominal | stack | realtime_noview | 3/3 | 42.0 ± 0.0 [42–42] | 39.3 ± 4.6 | 102.6 ± 0.1 | 0.97 | 118.3 | 474 |
| nominal | stack | reference | 3/3 | 42.0 ± 0.0 [42–42] | 38.7 ± 5.8 | 102.5 ± 0.0 | 0.97 | 117.9 | 474 |
| nominal | stack | virtual_cam15hz | 3/3 | 39.3 ± 4.6 [34–42] | 34.3 ± 2.5 | 118.5 ± 1.7 | 0.84 | 94.3 | 472 |
| nominal | stack | virtual_noview | 3/3 | 39.3 ± 4.6 [34–42] | 37.7 ± 7.5 | 146.1 ± 4.3 | 0.68 | 130.7 | 476 |
| nominal | stack | virtual_threads1 | 3/3 | 39.3 ± 4.6 [34–42] | 39.3 ± 4.6 | 143.2 ± 0.5 | 0.70 | 127.7 | 475 |

## Reproducibility
| scenario | strategy | profile | seed | repeats | distinct scores | distinct traces | distinct decision chronologies | first divergence (sim s) | max position deviation yellow / blue / PAMI (mm) |
|---|---|---|---|---|---|---|---|---|---|
| nominal | stack | realtime_noview | 1 | 3 | 2 | 3 | 3 | 0.58 | 1317.050 / 1324.471 / 0.000 |
| nominal | stack | reference | 1 | 3 | 2 | 3 | 3 | 0.03 | 1338.616 / 1312.564 / 0.000 |
| nominal | stack | virtual_cam15hz | 1 | 3 | 3 | 3 | 3 | 39.65 | 1077.979 / 1097.447 / 0.000 |
| nominal | stack | virtual_noview | 1 | 3 | 3 | 3 | 3 | 0.75 | 1132.063 / 1356.232 / 0.000 |
| nominal | stack | virtual_threads1 | 1 | 3 | 2 | 3 | 3 | 0.75 | 1497.015 / 1280.307 / 0.000 |

## Cost
```json
{
 "workers": 1,
 "matches_ok": 15,
 "matches_total": 15,
 "campaign_wall_s": 1842.2,
 "cpu_s_total": 1766.7,
 "matches_per_hour": 29.31,
 "matches_per_cpu_hour": 30.57,
 "mean_wall_s": 122.6,
 "mean_cores_per_match": 0.98,
 "peak_rss_mb_max": 476.0,
 "mean_load1": 5.7,
 "forced_steps_total": 0
}
```

# Campaign results/mirror-validation/virtual_w4

Godot 4.7.1.stable.official.a13da4feb, Python 3.12.13, macOS-27.2.1-arm64-arm-64bit (12 CPUs), commit 301e7a4902 (modified tree)

## Results
| scenario | strategy | profile | n ok / n | yellow mean ± sd [min–max] | blue mean ± sd | wall s (mean ± sd) | sim/wall | CPU-s / match | peak RSS MB |
|---|---|---|---|---|---|---|---|---|---|
| nominal | stack | virtual_noview | 3/3 | 39.3 ± 4.6 [34–42] | 42.0 ± 0.0 | 179.9 ± 1.3 | 0.56 | 152.7 | 444 |
| stress | stack | virtual_noview | 3/3 | 5.0 ± 0.0 [5–5] | 1.7 ± 2.9 | 193.2 ± 9.9 | 0.52 | 177.3 | 478 |

## Reproducibility
| scenario | strategy | profile | seed | repeats | distinct scores | distinct traces | distinct decision chronologies | first divergence (sim s) | max position deviation yellow / blue / PAMI (mm) |
|---|---|---|---|---|---|---|---|---|---|
| nominal | stack | virtual_noview | 1 | 3 | 2 | 3 | 3 | 0.75 | 1382.010 / 1270.809 / 0.000 |
| stress | stack | virtual_noview | 1 | 3 | 2 | 3 | 3 | 1.00 | 1204.824 / 311.472 / 0.000 |

## Cost
```json
{
 "workers": 4,
 "matches_ok": 6,
 "matches_total": 6,
 "campaign_wall_s": 386.1,
 "cpu_s_total": 990.0,
 "matches_per_hour": 55.94,
 "matches_per_cpu_hour": 21.82,
 "mean_wall_s": 186.6,
 "mean_cores_per_match": 0.88,
 "peak_rss_mb_max": 478.1,
 "mean_load1": 6.5,
 "forced_steps_total": 0
}
```

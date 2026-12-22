# Campaign results/pami-ordered

Godot 4.7.1.stable.official.a13da4feb, Python 3.12.13, macOS-27.2.1-arm64-arm-64bit (12 CPUs), commit 301e7a4902 (modified tree)

## Results
| scenario | strategy | profile | n ok / n | yellow mean ± sd [min–max] | blue mean ± sd | wall s (mean ± sd) | sim/wall | CPU-s / match | peak RSS MB |
|---|---|---|---|---|---|---|---|---|---|
| nominal | pami | virtual_ordered | 10/10 | 20.0 ± 0.0 [20–20] | 10.0 ± 0.0 | 74.2 ± 1.0 | 1.35 | 46.2 | 276 |
| radio_stress | pami | virtual_ordered | 10/10 | 20.0 ± 0.0 [20–20] | 10.0 ± 0.0 | 73.1 ± 0.0 | 1.37 | 46.1 | 277 |

## Reproducibility
| scenario | strategy | profile | seed | repeats | distinct scores | distinct traces | distinct decision chronologies | first divergence (sim s) | max position deviation yellow / blue / PAMI (mm) |
|---|---|---|---|---|---|---|---|---|---|
| nominal | pami | virtual_ordered | 11 | 10 | 1 | 1 | 3 | none (identical) | 0.000 / 0.000 / 0.000 |
| radio_stress | pami | virtual_ordered | 11 | 10 | 1 | 1 | 2 | none (identical) | 0.000 / 0.000 / 0.000 |

## Cost
```json
{
 "workers": 4,
 "matches_ok": 20,
 "matches_total": 20,
 "campaign_wall_s": 370.0,
 "cpu_s_total": 923.2,
 "matches_per_hour": 194.59,
 "matches_per_cpu_hour": 77.99,
 "mean_wall_s": 73.6,
 "mean_cores_per_match": 0.63,
 "peak_rss_mb_max": 276.6,
 "mean_load1": 6.6,
 "forced_steps_total": 0
}
```

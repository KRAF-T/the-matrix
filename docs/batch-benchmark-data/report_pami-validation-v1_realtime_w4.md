# Campaign results/pami-validation-v1/realtime_w4

Godot 4.7.1.stable.official.a13da4feb, Python 3.12.13, macOS-27.2.1-arm64-arm-64bit (12 CPUs), commit 301e7a4902 (modified tree)

## Results
| scenario | strategy | profile | n ok / n | yellow mean ± sd [min–max] | blue mean ± sd | wall s (mean ± sd) | sim/wall | CPU-s / match | peak RSS MB |
|---|---|---|---|---|---|---|---|---|---|
| nominal | pami | realtime | 10/10 | 20.0 ± 0.0 [20–20] | 10.0 ± 0.0 | 101.2 ± 0.4 | 0.99 | 42.3 | 273 |
| radio_stress | pami | realtime | 10/10 | 20.0 ± 0.0 [20–20] | 10.0 ± 0.0 | 100.8 ± 0.1 | 0.99 | 42.6 | 273 |

## Reproducibility
| scenario | strategy | profile | seed | repeats | distinct scores | distinct traces | distinct decision chronologies | first divergence (sim s) | max position deviation yellow / blue / PAMI (mm) |
|---|---|---|---|---|---|---|---|---|---|
| nominal | pami | realtime | 11 | 10 | 1 | 10 | 10 | 0.03 | 0.000 / 0.000 / 76.792 |
| radio_stress | pami | realtime | 11 | 10 | 1 | 10 | 10 | 0.01 | 0.000 / 0.000 / 22.484 |

## Cost
```json
{
 "workers": 4,
 "matches_ok": 20,
 "matches_total": 20,
 "campaign_wall_s": 506.9,
 "cpu_s_total": 849.6,
 "matches_per_hour": 142.04,
 "matches_per_cpu_hour": 84.74,
 "mean_wall_s": 101.0,
 "mean_cores_per_match": 0.42,
 "peak_rss_mb_max": 273.2,
 "mean_load1": 7.4
}
```

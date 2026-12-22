# Campaign results/pami-validation-v2/virtual_w1

Godot 4.7.1.stable.official.a13da4feb, Python 3.12.13, macOS-27.2.1-arm64-arm-64bit (12 CPUs), commit 301e7a4902 (modified tree)

## Results
| scenario | strategy | profile | n ok / n | yellow mean ± sd [min–max] | blue mean ± sd | wall s (mean ± sd) | sim/wall | CPU-s / match | peak RSS MB |
|---|---|---|---|---|---|---|---|---|---|
| nominal | pami | virtual | 10/10 | 20.0 ± 0.0 [20–20] | 10.0 ± 0.0 | 61.8 ± 1.0 | 1.62 | 43.9 | 277 |
| radio_stress | pami | virtual | 10/10 | 20.0 ± 0.0 [20–20] | 10.0 ± 0.0 | 62.2 ± 0.0 | 1.61 | 43.9 | 277 |

## Reproducibility
| scenario | strategy | profile | seed | repeats | distinct scores | distinct traces | distinct decision chronologies | first divergence (sim s) | max position deviation yellow / blue / PAMI (mm) |
|---|---|---|---|---|---|---|---|---|---|
| nominal | pami | virtual | 11 | 10 | 1 | 1 | 2 | none (identical) | 0.000 / 0.000 / 0.000 |
| radio_stress | pami | virtual | 11 | 10 | 1 | 1 | 2 | none (identical) | 0.000 / 0.000 / 0.000 |

## Cost
```json
{
 "workers": 1,
 "matches_ok": 20,
 "matches_total": 20,
 "campaign_wall_s": 1243.2,
 "cpu_s_total": 877.9,
 "matches_per_hour": 57.92,
 "matches_per_cpu_hour": 82.02,
 "mean_wall_s": 62.0,
 "mean_cores_per_match": 0.71,
 "peak_rss_mb_max": 276.8,
 "mean_load1": 4.5,
 "forced_steps_total": 0
}
```

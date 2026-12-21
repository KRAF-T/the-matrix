## Throughput and cost

| campaign | workers | matches ok | wall (s) | matches / hour | speed-up vs first | efficiency | CPU-s / match | matches / CPU-hour | mean cores / match | mean wall / match (s) | host load at start | forced steps |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| virtual_w1 | 1 | 20/20 | 1243 | 57.92 | 1.00 | 1.00 | 43.9 | 82.02 | 0.71 | 62.0 | 4.5 | 0 |
| virtual_w2 | 2 | 20/20 | 637 | 113.10 | 1.95 | 0.98 | 43.8 | 82.11 | 0.69 | 63.4 | 6.1 | 0 |
| virtual_w4 | 4 | 20/20 | 331 | 217.39 | 3.75 | 0.94 | 45.3 | 79.51 | 0.69 | 65.9 | 9.7 | 0 |
| virtual_w8 | 8 | 20/20 | 226 | 318.58 | 5.50 | 0.69 | 51.9 | 69.35 | 0.68 | 76.9 | 13.4 | 0 |
| realtime_w4 | 4 | 20/20 | 507 | 142.04 | 2.45 | 0.61 | 42.5 | 84.74 | 0.42 | 101.0 | 7.4 | – |

## Parity of outcomes with the first campaign (same tasks)

| campaign | scenario | strategy | profile | n | Δ mean score yellow | Δ mean score blue | Mann-Whitney p (yellow+blue) | identical physics trace for same seed | identical decision chronology |
|---|---|---|---|---|---|---|---|---|---|
| virtual_w2 | nominal | pami | virtual | 10 vs 10 | 0.00 | 0.00 | 1.000 | 10/10 | 8/10 |
| virtual_w2 | radio_stress | pami | virtual | 10 vs 10 | 0.00 | 0.00 | 1.000 | 10/10 | 5/10 |
| virtual_w4 | nominal | pami | virtual | 10 vs 10 | 0.00 | 0.00 | 1.000 | 10/10 | 6/10 |
| virtual_w4 | radio_stress | pami | virtual | 10 vs 10 | 0.00 | 0.00 | 1.000 | 10/10 | 7/10 |
| virtual_w8 | nominal | pami | virtual | 10 vs 10 | 0.00 | 0.00 | 1.000 | 10/10 | 5/10 |
| virtual_w8 | radio_stress | pami | virtual | 10 vs 10 | 0.00 | 0.00 | 1.000 | 10/10 | 5/10 |

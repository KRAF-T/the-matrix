## Throughput and cost

| campaign | workers | matches ok | wall (s) | matches / hour | speed-up vs first | efficiency | CPU-s / match | matches / CPU-hour | mean cores / match | mean wall / match (s) | host load at start | forced steps |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| w1 | 1 | 15/15 | 1842 | 29.31 | 1.00 | 1.00 | 117.8 | 30.57 | 0.98 | 122.6 | 5.7 | 0 |
| virtual_w4 | 4 | 6/6 | 386 | 55.94 | 1.91 | 0.48 | 165.0 | 21.82 | 0.88 | 186.6 | 6.5 | 0 |

## Parity of outcomes with the first campaign (same tasks)

| campaign | scenario | strategy | profile | n | Δ mean score yellow | Δ mean score blue | Mann-Whitney p (yellow+blue) | identical physics trace for same seed | identical decision chronology |
|---|---|---|---|---|---|---|---|---|---|
| virtual_w4 | nominal | stack | virtual_noview | 3 vs 3 | 0.00 | 4.33 | 0.480 | 0/3 | 0/3 |

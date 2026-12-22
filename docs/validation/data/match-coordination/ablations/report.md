| Scenario | Strategy | n | Score median | mean | IQR | min / max | Full returns | PAMI median | PAMI = 10 | Wall (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| blocker | abl_dynamic | 5 | 29 | 30.0 | 0 | 29 / 34 | 1/5 | 5 | 0/5 | 107 |
| blocker | abl_lidar | 5 | 13 | 14.0 | 0 | 8 / 23 | 1/5 | 5 | 0/5 | 107 |
| blocker | abl_time | 5 | 13 | 14.0 | 0 | 13 / 18 | 0/5 | 5 | 0/5 | 108 |
| blocker | abl_time_pami | 5 | 13 | 13.0 | 0 | 8 / 18 | 0/5 | 5 | 0/5 | 107 |
| blocker | coord_stack | 5 | 39 | 36.4 | 5 | 31 / 39 | 5/5 | 5 | 0/5 | 110 |
| blocker | ref_stack | 5 | 23 | 18.0 | 10 | 8 / 23 | 3/5 | 5 | 0/5 | 108 |

Paired by seed (candidate - reference, score of the main robot):

| Scenario | Comparison | n pairs | Mean diff | Median diff | Wins / ties / losses | Bootstrap 95 % CI of the mean |
|---|---|---|---|---|---|---|
| blocker | abl_dynamic vs ref_stack | 5 | +12.0 | +6 | 5 / 0 / 0 | [+6.0, +20.0] |
| blocker | abl_lidar vs ref_stack | 5 | -4.0 | +0 | 0 / 3 / 2 | [-8.0, +0.0] |
| blocker | abl_time vs ref_stack | 5 | -4.0 | -10 | 2 / 0 / 3 | [-10.0, +2.0] |
| blocker | abl_time_pami vs ref_stack | 5 | -5.0 | -5 | 0 / 2 / 3 | [-9.0, -1.0] |
| blocker | coord_stack vs ref_stack | 5 | +18.4 | +16 | 5 / 0 / 0 | [+12.8, +24.0] |

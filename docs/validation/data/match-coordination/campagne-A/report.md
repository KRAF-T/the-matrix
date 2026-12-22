| Scenario | Strategy | n | Score median | mean | IQR | min / max | Full returns | PAMI median | PAMI = 10 | Wall (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| beacon_loss | coord_stack | 10 | 49.5 | 48.6 | 7.25 | 44 / 52 | 10/10 | 10 | 8/10 | 107 |
| beacon_loss | ref_stack | 10 | 47 | 48.5 | 3.75 | 47 / 52 | 10/10 | 5 | 3/10 | 106 |
| blocker | coord_stack | 10 | 39 | 38.2 | 0 | 31 / 39 | 10/10 | 5 | 0/10 | 109 |
| blocker | ref_stack | 10 | 13 | 13.0 | 0 | 13 / 13 | 0/10 | 5 | 0/10 | 108 |
| idle | coord_stack | 10 | 52 | 49.7 | 5 | 44 / 52 | 10/10 | 10 | 7/10 | 106 |
| idle | ref_stack | 10 | 52 | 50.5 | 3.75 | 47 / 52 | 10/10 | 10 | 7/10 | 106 |
| manip_fail | coord_stack | 10 | 45.5 | 47.0 | 8 | 39 / 52 | 10/10 | 10 | 8/10 | 107 |
| manip_fail | ref_stack | 10 | 52 | 50.0 | 5 | 47 / 52 | 10/10 | 10 | 6/10 | 107 |
| net_interrupted | coord_stack | 10 | 52 | 48.6 | 6 | 39 / 52 | 10/10 | 10 | 8/10 | 106 |
| net_interrupted | ref_stack | 10 | 52 | 51.0 | 0 | 47 / 52 | 10/10 | 10 | 8/10 | 106 |
| slip | coord_stack | 10 | 23 | 22.4 | 2.25 | 15 / 28 | 6/10 | 10 | 6/10 | 107 |
| slip | ref_stack | 10 | 28.5 | 26.6 | 8 | 13 / 36 | 7/10 | 5 | 2/10 | 107 |

Paired by seed (candidate - reference, score of the main robot):

| Scenario | Comparison | n pairs | Mean diff | Median diff | Wins / ties / losses | Bootstrap 95 % CI of the mean |
|---|---|---|---|---|---|---|
| beacon_loss | coord_stack vs ref_stack | 10 | +0.1 | +0 | 4 / 3 / 3 | [-3.0, +3.0] |
| blocker | coord_stack vs ref_stack | 10 | +25.2 | +26 | 10 / 0 / 0 | [+23.6, +26.0] |
| idle | coord_stack vs ref_stack | 10 | -0.8 | +0 | 1 / 7 / 2 | [-2.9, +1.0] |
| manip_fail | coord_stack vs ref_stack | 10 | -3.0 | -1.5 | 0 / 5 / 5 | [-5.4, -1.1] |
| net_interrupted | coord_stack vs ref_stack | 10 | -2.4 | +0 | 0 / 7 / 3 | [-4.8, +0.0] |
| slip | coord_stack vs ref_stack | 10 | -4.2 | -5.5 | 2 / 2 / 6 | [-9.1, +1.2] |

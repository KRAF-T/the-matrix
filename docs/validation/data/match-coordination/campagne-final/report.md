| Scenario | Strategy | n | Score median | mean | IQR | min / max | Full returns | PAMI median | PAMI = 10 | Wall (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| beacon_loss | coord_stack | 10 | 47 | 46.6 | 5 | 31 / 52 | 10/10 | 5 | 4/10 | 108 |
| beacon_loss | ref_stack | 10 | 47 | 45.4 | 8.25 | 32 / 52 | 9/10 | 5 | 4/10 | 108 |
| blocker | coord_stack | 10 | 39 | 37.2 | 3.75 | 31 / 39 | 10/10 | 5 | 0/10 | 110 |
| blocker | ref_stack | 10 | 13 | 15.0 | 7.5 | 8 / 23 | 3/10 | 5 | 0/10 | 107 |
| idle | coord_stack | 10 | 49.5 | 47.9 | 7.25 | 39 / 52 | 10/10 | 10 | 6/10 | 111 |
| idle | ref_stack | 10 | 49.5 | 49.0 | 5 | 42 / 52 | 10/10 | 7.5 | 5/10 | 106 |
| manip_fail | coord_stack | 10 | 49.5 | 49.2 | 5 | 44 / 52 | 10/10 | 10 | 6/10 | 109 |
| manip_fail | ref_stack | 10 | 52 | 48.7 | 5 | 39 / 52 | 10/10 | 10 | 6/10 | 106 |
| net_interrupted | coord_stack | 10 | 47 | 46.8 | 8 | 39 / 52 | 10/10 | 10 | 6/10 | 111 |
| net_interrupted | ref_stack | 10 | 49.5 | 48.4 | 5 | 39 / 52 | 10/10 | 10 | 6/10 | 108 |
| slip | coord_stack | 10 | 23 | 23.4 | 5 | 15 / 28 | 10/10 | 5 | 4/10 | 108 |
| slip | ref_stack | 10 | 20.5 | 21.6 | 9.5 | 13 / 36 | 6/10 | 5 | 1/10 | 106 |

Paired by seed (candidate - reference, score of the main robot):

| Scenario | Comparison | n pairs | Mean diff | Median diff | Wins / ties / losses | Bootstrap 95 % CI of the mean |
|---|---|---|---|---|---|---|
| beacon_loss | coord_stack vs ref_stack | 10 | +1.2 | +0 | 3 / 5 / 2 | [-1.7, +3.9] |
| blocker | coord_stack vs ref_stack | 10 | +22.2 | +26 | 10 / 0 / 0 | [+17.8, +26.0] |
| idle | coord_stack vs ref_stack | 10 | -1.1 | +0 | 2 / 5 / 3 | [-3.9, +1.5] |
| manip_fail | coord_stack vs ref_stack | 10 | +0.5 | +0 | 2 / 7 / 1 | [-1.9, +2.9] |
| net_interrupted | coord_stack vs ref_stack | 10 | -1.6 | +0 | 1 / 6 / 3 | [-4.8, +1.6] |
| slip | coord_stack vs ref_stack | 10 | +1.8 | +2.5 | 5 / 1 / 4 | [-3.9, +7.5] |

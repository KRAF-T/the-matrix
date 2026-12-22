"""MATCH-COORDINATION-001: conditional objective selection, time budget and robot/PAMI coordination.

Pure, deterministic building blocks (no I/O, no simulator access) used by ``coordination.strategy``:

* ``corridors``  - where the PAMIs will drive from 85 s and when the main robot must be out of the way;
* ``durations``  - measured action durations and the online correction of the estimate;
* ``director``   - receding-horizon choice of the next objective, with an explicit, loggable decision table;
* ``intent``     - compact robot -> station message (state, pose, corridor release time).

See docs/match-coordination.md.
"""

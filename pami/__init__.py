"""PAMI douve V1: on-board control program and its link to the simulator.

The PAMI follows one of a few *prepared* paths chosen by the team station (``team_station``); it never plans a
detour.  Its only exteroceptive sensor is a forward single-beam rangefinder (TF-Luna), used to stop and resume on
the same path.  See docs/pami-integration.md.
"""

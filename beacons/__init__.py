"""Distributed perception (DISTRIBUTED-PERCEPTION-001).

Each fixed camera of a team ("beacon") has its own computer (planned: a Raspberry Pi) that analyses its own
images and publishes timestamped observations to the team's robot.  Video never crosses the robot link.

* ``contract``   observation contract (schema ``beacon-observation/1``), wire encoding, team authentication.
* ``perception`` image -> observations pipeline (ArUco, calibrated PnP), reused from ``autonomy.vision``.
* ``node``       one beacon process: camera input, acquisition/processing/publication scheduling, local raw
                 recording, outage simulation.
* ``netem``      network emulator between a team's beacons and its robot (latency, jitter, bandwidth, loss,
                 bursts, outages), a separate process.
* ``receiver``   robot side: authenticated UDP reception and bookkeeping.
* ``fusion``     robot side: fusion of the observations into the state estimator.

Nothing here reads simulator ground truth: the beacon only sees JPEG images and its calibration file.
"""

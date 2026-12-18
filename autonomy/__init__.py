"""Sensor-only autonomous match baseline (PERCEPTION-DRIVEN-MATCH-001).

Runtime modules (acquisition, odometry, imu, estimator, vision, lidar, control,
manipulation, strategy, controller) consume only sensor contracts, calibration,
the static field map and the known initial pose.  Ground truth is confined to
``autonomy.evaluation`` and is never imported by runtime modules; see
``tests/python/test_autonomy_audit.py``.
"""

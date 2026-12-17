# Sensor recording validation

A graphical Godot instance on isolated ports recorded a full 100.0-second match
with the default configuration, `--sensor-foundations --clean --evaluation`,
drive commands and separate opt-in ground truth. The completion barrier froze
the source and reported 3,000 scheduled frames for each camera, 10,000 IMU
samples, 10,000 encoder samples and 1,000 LiDAR scans. The session contained
exactly those 30,000 measurements, with sequences beginning at zero and no gaps,
no receiver packet drops, and matching session identity. It was marked complete.
The validator reported no errors. The SQLite file was 439,107,584 bytes;
separate ground truth was 4,113,700 bytes, with 479 samples and 479 command
records. The large session is not stored in Git.

The isolated simulator was stopped before two offline replays of the complete
session. Both processed all 30,000 measurements and produced SHA-256
`f009d99eea5e00d4d043dd5c31efb1ebac30760a072a479ed8dd650afe975f5a`.
The two runs took 26.56 and 28.01 seconds respectively on this machine, including
JSON deserialization and example processing. Validation took 11.94 seconds.
A point-in-time RSS reading during recording was 26,080 KiB for the recorder and
148,960 KiB for Godot; these are snapshots, not peak memory or guarantees.

The opt-in integration suite starts separate headless simulators on isolated ports.
With cameras, LiDAR and IMU disabled, only encoders appeared in the barrier and
the session completed and validated. In the slow-consumer test, processing was
delayed until the bounded encoder queue overflowed. One observed run scheduled
695 measurements and retained 512, starting at sequence 183: 183 measurements
were missing. The automated test confirms the recorder reports a count difference,
marks the session incomplete and fails integrity validation. This is explicit loss
detection, not source backpressure or a lossless guarantee under overload.

Run `python3 -m unittest discover -s tests/python -q` for unit tests and
`RUN_RECORDING_INTEGRATION=1 python3 -m unittest discover -s tests/python -p
test_recording_integration.py -v` for the two local-port integration tests.
The default suite has 23 tests, of which 19 pass and 4 opt-in Godot integration
tests are skipped. The two barrier integration tests passed separately. Camera
JPEG and calibration round trips are covered by contract tests; the live
transport boundary was not separately instrumented to compare original bytes.
Recording throughput and peak memory limits have not been characterized.

After rebasing onto integrated main, the barrier integration suite also passed
with progressive LiDAR and 0.3 seconds of simulated LiDAR, IMU and encoder
latency. It verifies a complete session, matching LiDAR count and integrity;
the existing disabled-stream and slow-consumer cases also passed. The barrier
flushes acquired samples waiting for delivery, but excludes an unfinished scan.

## Preliminary storage comparison

On this machine, a local SQLite microbenchmark wrote 100 copies of the camera
team's 4624×3472 JPEG (1,106,662 bytes each), committing each row, and read and
verified each copy. Base64 JSON occupied 147,873,792 bytes and took 0.836 s to
write and 0.434 s to read; native BLOBs occupied 110,804,992 bytes and took
0.290 s to write and 0.084 s to read. This is a short cached storage experiment,
not a sustained disk benchmark or a live camera recording. Version 2 uses
BLOBs; existing version 1 sessions remain supported. Peak memory and live
acquisition-to-replay fidelity require the integrated 16 MP test.

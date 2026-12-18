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
test_recording_integration.py -v` for the local-port integration tests.
At the time of the original run, the default suite had 23 tests; the two
barrier integration tests passed separately. Camera
JPEG and calibration round trips are covered by contract tests; the live
transport boundary was not instrumented in that run; the later 16 MP test below
compares encoded source bytes directly.
The original 100-second run did not measure throughput or peak memory.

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
BLOBs; existing version 1 sessions remain supported. The live combined-branch
measurements below cover memory and acquisition-to-replay fidelity separately.

## Live 16 MP combined-branch validation

On 2026-12-18, a temporary combined checkout joined recording commit `375a2f2`
on main `88b1075` with the camera team's local commit `cc03555`. The temporary
merge resolved camera/command port and profile-name conflicts and combined both
configurations; it is not an integrated or merged camera PR. Godot 4.7.1 ran
graphically on the Apple M3 Pro. The central Hawkeye profile was 4624×3472 at
10 Hz simulation time, with the other cameras disabled; progressive LiDAR,
IMU and encoders remained enabled with 0.2 s simulated latency.

In a 20.09 s simulation (27.50 s wall time), the complete recording contained
200 camera frames, 200 completed LiDAR scans, and 2,009 samples each from IMU
and encoders. Barrier counts matched, with no gaps or receiver packet drops;
integrity validation passed. The database was 228,917,248 bytes, or 7.94 MiB/s
of database growth averaged over recording wall time. macOS process accounting
reported 481,959,936 written bytes, or 16.71 MiB/s over the same interval;
this includes SQLite journal and other process writes and is not an isolated
physical device benchmark. Recorder maximum RSS was 40,321,024 bytes. Godot
RSS sampled every 100 ms peaked at 469,856 KiB, a sampled lower bound on its
true peak. Offline replay with Godot stopped read all 4,418 measurements in
0.645 s (338 MiB/s based on database size), with data potentially served from
cache. A separate CLI replay took 0.63 s and reached 42,532,864 bytes maximum
RSS as reported by `/usr/bin/time -l`.

All 200 JPEG SHA-256 values captured at the receiver matched replay. In a second
short run, the temporary Godot checkout wrote each freshly encoded JPEG before
transport to a separate file. Direct byte comparisons against replay passed for
all 21 frames, with matching counts, a complete barrier and no validation errors.
The separate evidence writes make that run unsuitable as a throughput result.
These are short, host-specific tests, not a 100-second 16 MP capacity guarantee.
`validation/benchmark_recording_live_16mp.py --session /tmp/NEW_SESSION` can
repeat the measurement on macOS in a checkout containing the camera profiles;
`--direct` compares the receiver's image bytes in memory and increases RSS.
Capturing the encoder output itself requires the temporary instrumentation above.

## Final regression against integrated main

On 2026-12-18, the PR branch based on main `88b1075` passed all 25 Godot
regression scripts, including the non-default configuration fixture, the
100-second simulated LiDAR match and the combined slip/IMU/progressive-LiDAR
check. `python3 -m unittest discover -s tests/python -v` ran 26 tests: 21 passed
and five opt-in simulator tests were skipped. Those five were then run separately
and passed: two lifecycle/queue tests and three recording tests covering disabled
sensors, delayed progressive LiDAR and slow-consumer loss detection. The Godot
regression scripts used fixed-frame execution; the opt-in networking tests ran
with normal timing.

## All-stream 16 MP recording with camera backpressure

On 2026-12-18, a graphical 100.0-second match used the Hawkeye 4624×3472
central camera at 10 Hz, lateral and robot cameras at 30 Hz, IMU and encoders
at 100 Hz, and progressive LiDAR at 10 Hz. LiDAR, IMU and encoder delivery
latency was configured to 0.2 simulated seconds. The recording mode paused
physics while each camera capture and packet send completed. The session
completed with 1,000 central, 3,000 lateral, 3,000 robot, 10,000 IMU, 10,000
encoder and 1,000 LiDAR measurements. All sequences and completion counts
matched, the receiver reported no packet drops, and integrity validation passed.
The 7,000 received JPEG hashes matched replay. This checks Python receiver to
replay, not Godot encoder output before transport. Two offline example processing
runs after Godot stopped each processed 28,000 measurements and produced SHA-256
`0a0b977113f07c6c908f104f20fc16c8575cada43c707b5295418ae97a3130b2`.

The 1,318,846,464-byte database took 173.36 seconds wall time to record
(7.26 MiB/s database growth, including startup and completion). Process writes
were 3,006,095,360 bytes, averaging 16.54 MiB/s, including journal writes.
Replay of the raw session for JPEG comparison took 4.74 seconds (265.61 MiB/s,
potentially cached); the two example-processing passes took 9.01 and 8.87
seconds. Recorder peak RSS was 35,209,216 bytes. Godot's peak RSS sampled every
100 ms was 475,936 KiB, a lower bound rather than an exact process peak. The
session is not committed to Git. Measurements are specific to this machine and
configuration; recording pauses simulation and does not guarantee real-time speed.

For comparison, the same six-stream configuration without recording-mode
backpressure missed 21 central and 1,021 frames from each 30 Hz camera. Its
completion barrier correctly marked the recording incomplete. The old validator
reported 4,786 cascading discontinuities; advancing its per-sensor baseline after
each reported gap reports the 2,061 actual gap events on that recording.

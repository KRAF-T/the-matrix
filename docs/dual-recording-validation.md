# Experimental dual recording checks

The owner-scoped diagnostic recorder keeps the existing sensor contracts and
stores the match ID, owner, sensor ID and sequence distinctly. It binds each
owner to the current wire-session ID, checks camera calibrations and dimensions,
and checksums configuration, measurements, images and events. Replay can
select one owner and selected sensors. Tests cover two identically named IMUs
and cameras, a shared owner, dropped sequence numbers, corrupt rows,
calibrations and concurrent writers.

A short graphical integration test captured and replayed the two private
cameras, IMU, encoders and LiDAR for each robot. An idle headless 100-second
capture produced the following one-run measurements on this host:

- Capture wall time: 68.51 s; SQLite file: 46,354,432 bytes, approximately
  676,590 bytes per wall second including metadata and actuator events.
- Both teams: 10,000 encoder samples, 10,000 IMU samples and 1,000 LiDAR scans.
- Replay with per-measurement checksum verification: 42,000 measurements in
  0.64 s. The separate replay without per-row verification took 0.60 s.
- Validation correctly reports the capture as incomplete and lacking a trusted
  completion barrier. No camera frames were available in headless mode.

Machine-readable results are in `validation/results/dual-recording-current.json`.
Reproduce with a new session directory:

```sh
PYTHONPATH=. python3 validation/benchmark_dual_recording.py \
  --session /tmp/new-dual-capture --output /tmp/dual-result.json
```

This capture uses idle robots and occupies both command endpoints. It is not a
lossless capture of two independent strategies, does not record their commands,
and does not establish end-to-end sensor delivery or recording backpressure.
CPU/memory and high-resolution sustained recording throughput are not measured
by this test. See the separate supervised profiles below.

A separate end-to-end integration starts two authenticated controller
processes, sends independent forward commands, observes them on the supervisor
channel for 100 simulated seconds, and replays both owners' commands, actuator
feedback and nonvisual measurements. It confirms the diagnostic observer does
not consume either controller's sensor queue. This result is still marked
incomplete: the observer uses a bounded dropping queue, does not capture
cameras, and has no terminal barrier or guaranteed delivery.

The match-recording format version 2 additionally records per-owner event
counts. A barrier must supply both measurement and event counts before the
writer can mark a session complete; deleting a trailing command or lifecycle
event is then detected. The simulator supplies this barrier for the restricted
lossless profiles described below. Version 1 match recordings remain
readable.

## Limited lossless nonvisual profile

With both cameras and sensor delivery latencies disabled in headless mode, an
integration test ran two authenticated controllers through a 100-second match.
The completion barrier reconciled 10,000 encoder samples, 10,000 IMU samples
and 1,000 LiDAR scans for each team, plus the produced command, actuator and
lifecycle event counts. `validate_match_recording` returned no errors for that
restricted dataset. Separate tests exercised queue saturation, pause and
resume, observer timeout and observer disconnection. The supervisor uses a
bounded queue and a 30-second wall-clock stall deadline; the match ends on
observer failure rather than claiming completion.

This nonvisual test does not validate cameras, nonzero simulated delivery latency,
malicious controllers, or the complete competition recording requirements. Intentional encoder drops fail count reconciliation.


## Graphical five-camera profile

A supervised 100-second match with two authenticated controller processes
completed with five cameras at 64×64 pixels and 2 Hz each, zero simulated
sensor delivery latency, and shared central ownership. The completion barrier
reconciled 43,000 measurements, including 200 consecutive JPEG frames per
camera, and `validate_match_recording` returned no errors. One run took
103.32 wall seconds and produced a 55,136,256-byte SQLite database containing
1,983,601 JPEG bytes. The machine-readable result is
`validation/results/dual-camera-recording-current.json`.

```sh
RUN_GODOT_INTEGRATION=1 LOSSLESS_CAMERAS=1 \
  CAMERA_BENCHMARK_OUTPUT=/tmp/camera-result.json PYTHONPATH=tests/python \
  python3 -m unittest -v test_match_supervisor_integration.SupervisorTest.test_two_controllers_observed_through_full_match
```

A separate graphical test checks that a camera viewer disconnect does not stop
recording and that observer disconnection fails the match. A short render check
used one 4624×3472 lateral camera at 10 Hz; it is not a sustained benchmark.
The earlier full-match measurement used a reduced resolution and rate; CPU and peak memory were not measured. Queue byte limits are not whole-process memory limits.


### 1920×1440 and delayed sensors

One 100-second simulated graphical match recorded five 1920×1440 cameras at
2 Hz each with both controllers running and shared central ownership. IMU,
encoder and LiDAR latencies were respectively 0.9, 0.8 and 0.7 simulated
seconds for yellow, and 0.6, 0.5 and 0.4 seconds for blue. Offline validation found no errors in 43,000
measurements, including 1,000 JPEGs. Recording took 98.72 wall seconds and
produced a 263,258,112-byte database containing 209,881,662 JPEG bytes. See
`validation/results/dual-camera-high-resolution-current.json`.

```sh
RUN_GODOT_INTEGRATION=1 LOSSLESS_CAMERAS=1 LOSSLESS_LATENCY=1 \
  CAMERA_RESOLUTION=1920x1440 MATCH_WALL_TIMEOUT=900 \
  CAMERA_BENCHMARK_OUTPUT=/tmp/camera-high-res.json PYTHONPATH=tests/python \
  python3 -m unittest -v test_match_supervisor_integration.SupervisorTest.test_two_controllers_observed_through_full_match
```

The terminal drain was also exercised with a saturated observation queue.
The high-resolution measurement is a single run at 2 Hz, not a reference
4624×3472/10 Hz benchmark. CPU and peak memory were not measured. Latencies
over one simulated second, hostile-controller isolation and full competition
validation remain open.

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
by this test. The complete dual supervisor, external completion barrier,
recording backpressure and crash/disconnect handling remain to be implemented.

A separate end-to-end integration starts two authenticated controller
processes, sends independent forward commands, observes them on the supervisor
channel for 100 simulated seconds, and replays both owners' commands, actuator
feedback and nonvisual measurements. It confirms the diagnostic observer does
not consume either controller's sensor queue. This result is still marked
incomplete: the observer uses a bounded dropping queue, does not capture
cameras, and has no terminal barrier or guaranteed delivery.

The match-recording format version 2 additionally records per-owner event
counts. A trusted external barrier must supply both measurement and event
counts before the writer can mark a session complete; deleting a trailing
command or lifecycle event is then detected. This accounting mechanism is
covered by tests, but the live simulator does not yet supply that trusted
barrier. Version 1 match recordings remain readable.

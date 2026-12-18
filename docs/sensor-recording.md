# Sensor recording and replay

Version 2 sessions are directories containing `session.sqlite3` and, only when
explicitly enabled, `ground_truth.jsonl`. SQLite stores the configuration,
calibrations, software/session metadata, command events and each version 1
sensor contract as JSON. Camera image bytes are stored in a native SQLite BLOB
and are never recompressed; the JSON representation has an empty image field.
The measurement checksum covers the UTF-8 JSON followed by the BLOB bytes.
Version 1 sessions with base64 images remain readable and validatable. SQLite
transactions persist each measurement. A new session starts incomplete, so an interruption cannot create
a complete session accidentally. Large generated sessions should stay out of Git.

## Completion and loss accounting

The recorder explicitly enables recording mode before starting the simulator.
While a camera capture or packet send is pending, the whole physics scene pauses;
the camera receiver uses a bounded blocking queue, propagating backpressure over
TCP. This can make simulation slower than wall time. Live perception retains
its bounded drop-oldest policy. Non-camera source queues remain bounded, and
any loss or disconnect must still be detected by the completion checks below.
Recording mode uses a 30-second monotonic wall-clock deadline while waiting for
the first camera connection or a capture and its delivery. A camera disconnect,
empty image/failed JPEG or deadline expiry aborts the recording, stops drive and
leaves physics frozen. Status exposes `recording_state` and `recording_error`;
the recorder reports the failure and leaves its session incomplete. Loss of the
command client also aborts an active recording. Restart Godot to reset an
aborted or finalized session. A synchronous renderer or operating-system call
that itself never returns cannot be preempted by this in-process watchdog.
At the requested simulation time, the recorder sends `recording_barrier`. Godot
freezes physics on its main thread and returns the session identity and final
scheduled count for each enabled sensor. It flushes acquired LiDAR, IMU and
encoder samples still waiting for simulated delivery latency, since simulation
time no longer advances. Progressive LiDAR counts completed scans, excluding a
partially acquired scan at the freeze. Queue limits still apply and any resulting
loss makes the session incomplete. Camera packets already being rendered or
sent may still arrive. The recorder continues consuming until all expected counts
have been persisted or the configurable drain timeout expires. It then compares
counts and contiguous sequence numbers beginning at zero, checks session identity,
and checks the camera receiver's packet-drop counter. The snapshot, received
counts and discrepancies are stored in the database. A mismatch, queue drop,
connection error, interruption or timeout leaves the session incomplete and returns
a nonzero exit code. The completion barrier detects losses that backpressure
cannot prevent, including non-camera queue overflow.
The barrier freezes the simulator; start a fresh instance for another recording.

The scheduled counts cover the complete match from sequence zero. They do not
prove that a rendered image has the intended content. This is a simulator
protocol, not a guarantee for future hardware sources. Clock synchronization and
sensor-level invalidity remain represented by the underlying contracts.

## Commands

Start `godot --path . -- --sensor-foundations --clean`, then
`python sensor_session.py record /path/to/new-session --seconds 100`. Use
`--forward 0.2` to send and record drive commands, and `--ground-truth` only
with Godot's `--evaluation` option to write separate `ground_truth.jsonl`.
The configuration passed with `--config` must match what Godot loaded; to choose
another configuration, pass `--sensor-config=/absolute/path.json` to Godot.
For concurrent instances, set Godot's `--stream-port` and `--command-port`, and
pass corresponding `--camera-port` and `--command-port` to the recorder.
The requested duration is in simulation time; the barrier may occur later due to
control polling. Use `--drain-timeout` to set the maximum time allowed to drain.

`python sensor_session.py inspect SESSION`, `stats SESSION`, `validate SESSION`,
`compare LEFT RIGHT`, and `replay SESSION [--realtime --speed 2]` run without
Godot. Validation checks SQLite integrity, measurement hashes, index/payload
consistency, calibration identity, session identity, sequence continuity, the
completion snapshot and final counts. These checks are not cryptographic
attestation: metadata, commands and ground-truth files are not authenticated.

Replay sorts by acquisition timestamp, then recorded ordinal for ties, including
out-of-order arrivals. Sensor and inclusive time filters are supported. Offline
and manual modes yield on demand; realtime waits according to timestamps and
speed. Each `measurements()` call starts again. The production replay interface
never yields ground truth. Generate a small synthetic example with
`python -m examples.create_session /tmp/sensor-example`; run
`python -m examples.perception --session /tmp/sensor-example`. The same
`process(source)` function works with a live simulator source.

`FreshSensorSource` is a separate live-consumer wrapper with a configurable
maximum measurement age and counters for stale or missing-timestamp observations.
It requires a trustworthy mapping between source and consumer monotonic clocks.
It does not change the underlying bounded queues or serve lossless replay.

See the [validation report](sensor-recording-validation.md) for the full-match,
delayed LiDAR and live 16 MP recording and JPEG comparisons.

# Sensor recording prototype

This prototype is not a complete recorder integration. `SessionRecorder` writes a
version 1 SQLite database containing JSON-serialized version 1 contracts. JPEG
bytes are base64 encoded without recompression. Configuration and calibration
are stored as JSON; each measurement has a SHA-256 payload checksum. SQLite is
portable and supports interrupted writes. A session starts incomplete and only an
explicit `close(complete=True)` marks it complete, provided no sequence gap was
observed. That flag is a caller assertion, not proof of source completeness:
initial or trailing losses and absent enabled streams cannot yet be detected.

Replay is independent of Godot. It orders by acquisition time and then recording
order; out-of-order input is reordered. Filtering uses sensor IDs and an inclusive
time interval. Offline and manual modes yield on demand; realtime sleeps according
to acquisition timestamps and speed. Each call to `measurements()` starts again.
The production replay iterator reads only measurements, never events or truth.
Events require an explicit opt-in to record ground truth. Simulator-side queues can
still drop samples and need further work before lossless capture can be claimed.

Run `python sensor_session.py inspect SESSION`, `validate SESSION`, or
`replay SESSION [--realtime --speed 2]`. Validation checks SQLite integrity,
payload hashes, consistency of row indexes with payloads, and sequence continuity.
It does not authenticate metadata, detect deleted trailing rows, or prove that
all expected measurements were received.

## Prototype simulator recording and live freshness

Start the simulator separately with `--sensor-foundations --clean`, then run
`python sensor_session.py record /path/to/new-session --seconds 100`. Use
`--forward 0.2` to send and record drive commands, and `--ground-truth` only
with Godot's `--evaluation` option to write separate `ground_truth.jsonl`.
The configuration file passed with `--config` must match the one loaded by Godot.
The command returns a nonzero status and marks the session incomplete because
camera and polled queues do not expose enough accounting to prove losslessness.
Do not treat this prototype as an acceptance-quality capture.

`python sensor_session.py stats SESSION` summarizes acquisition counts and time
ranges; `compare LEFT RIGHT` compares measurement content and order. The example
`python -m examples.perception --session SESSION` uses the same `process(source)`
function as `python -m examples.perception` against a live simulator. A live
`FreshSensorSource` wrapper accepts a maximum age and a clock offset, and counts
stale and missing-timestamp observations. It requires a trustworthy clock mapping;
it does not change or make the underlying bounded simulator queues lossless.

To run beside another simulator, use `--stream-port=18775 --command-port=18776`
when starting Godot and pass `--camera-port 18775 --command-port 18776` to
`record`. The recorder stops after the simulator clock reaches `--seconds`
(or the match ends); this is simulation time, not wall time. A match already
in progress does not start a new recording at time zero. Use a fresh instance.
Generate the reproducible synthetic example with
`python -m examples.create_session /tmp/sensor-example`, then replay it with
`python -m examples.perception --session /tmp/sensor-example`.

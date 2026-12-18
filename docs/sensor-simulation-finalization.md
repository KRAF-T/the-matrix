# SENSOR-SIMULATION-FINALIZATION-001 validation

This report covers the PR candidate based on main `0e6be1d999f9c7d3225d177eb7f9a0837060ddb4`. Runs were performed on 18 December 2026 on an Apple M3 Pro with Godot 4.7.1. Results are observations on this host, not real-time or memory guarantees. Large sessions remain outside Git. The 100-second runs used the final camera capture and backpressure implementation; subsequent recorder cleanup changes affect error handling and were tested separately. Both used 0.2 s simulated IMU, encoder and LiDAR delivery latency.

## Integrated recording and replay

| Configuration | Simulated / wall time | Measurements and missing samples | SQLite size | Peak RSS | Raw replay |
| --- | --- | --- | --- | --- | --- |
| Standard: three 640×360 cameras at 30 Hz, IMU and encoders at 100 Hz, LiDAR at 10 Hz | 100.0 / 104.43 s (0.958×) | 3,000 each camera, 10,000 each IMU and encoders, 1,000 LiDAR; 30,000 total, zero missing or receiver drops | 346,390,528 bytes | Godot 301,184 KiB sampled; recorder 34,324,480 bytes | 1.48 s |
| Hawkeye: 4624×3472 at 10 Hz plus two 30 Hz cameras and the same non-camera rates | 100.0 / 175.53 s (0.570×) | 1,000 central, 3,000 each auxiliary, 10,000 each IMU and encoders, 1,000 LiDAR; 28,000 total, zero missing or receiver drops | 1,301,151,744 bytes | Godot 474,256 KiB sampled; recorder 38,830,080 bytes | 4.51 s |
| Headless: cameras off, nominal drivetrain/IMU and progressive LiDAR imperfections and latency | 6.058 / 6.62 s (0.915×) | 605 each IMU and encoders, 60 LiDAR; 1,270 total, zero missing | 1,429,504 bytes | Godot 165,520 KiB sampled; recorder 22,216,704 bytes | 0.016 s |

All three sessions were marked complete, matched their completion barriers and passed integrity validation. Godot RSS was sampled every 100 ms and is a lower bound on peak memory; recorder peak is process accounting. Raw replay can be cached. The graphical runs compared receiver and replay SHA-256 for all 9,000 and 7,000 JPEGs respectively. This does not independently instrument the JPEG bytes before network delivery.

Two independent sensor-only example-processing passes over each stored session produced identical results:

| Configuration | Pass times | SHA-256 |
| --- | --- | --- |
| Standard | 4.43 / 3.87 s | `4228286d273cef09f28aaa3c4370c3eda9068d126b48fe1f55f3746fe3140e1c` |
| Hawkeye | 10.36 / 8.79 s | `a4f8dc6f69427ba7872d006de27e9345f8b22178df3d960ada4a451bddaf3adf` |
| Headless | 0.136 / 0.105 s | `233d9688c418e67233257fc1f3182fbed9fcd4ccd73546f92cd982775446643c` |

Replay is deterministic for each recorded session; physics and rendering are not claimed deterministic across machines or runs. Headless is a short degraded-mode operational check, not a 100-second capacity benchmark.

## Regression and failure tests

The complete Godot suite passed 35 scripts; the subsequently added pending-capture barrier regression passed separately (36 total). The Python suite passed 37 tests including all graphical and local-port opt-ins; two subsequently added abrupt process-termination tests passed separately (39 total). Tests used Python 3.9 with OpenCV available. The integration suite verifies a non-reading camera client triggers the wall-clock timeout, camera and command disconnects abort, a killed recorder leaves an incomplete session and freezes the simulator, and a terminated simulator leaves the session incomplete. Godot tests exercise a missing capture completion, failed JPEG encoding, camera disconnect and a pending capture at the final barrier. They verify the terminal pause cannot be cleared by delivery. Existing tests cover bounded queues, loss accounting, session restart, ground-truth isolation and normal sensor operation. No test can prove every operating-system, renderer or hardware failure mode.

Recording mode aborts with a visible status and error on camera connection/capture/delivery timeout, camera loss, encoding failure or command-client loss. Its 30-second timeout uses monotonic wall time while the scene tree is paused. The barrier owns a terminal pause; it cannot be cleared by later camera delivery. An interrupted or unreconciled SQLite session remains incomplete. Restart Godot after finalization or abort. A synchronous renderer or OS call that never returns cannot be preempted by the in-process watchdog; the recorder's command timeout detects a nonresponsive simulator, but an external process supervisor may be needed to terminate it.

## Limitations and next phase

The Hawkeye rate and resolution, all mounts and intrinsics, wheel geometry, IMU noise and bias, drivetrain slip and LiDAR error parameters are provisional; calibrate them with real measurements. Sensor queues and TCP buffers are bounded, but non-camera overload can make a recording explicitly incomplete. Backpressure reduces simulation speed. Cross-platform graphics, throughput and failure behavior need further coverage. The legacy match API exposes exact odometry; the sensor-only interface and replay isolate ground truth, with opt-in evaluation stored separately.

The `SensorSource` protocol, simulation and replay sources, timestamped contracts, calibration and frame transforms, optional evaluation interface, SQLite session format, and degradation profiles provide the extension points needed for perception experiments. No additional algorithm is included here. Within these documented limits, no remaining critical blocker was identified for SENSOR-LAB-001; hardware calibration and broader platform testing remain technical debt, not prerequisites for simulation experiments.

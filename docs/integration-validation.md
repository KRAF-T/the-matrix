# SENSOR-FOUNDATIONS-001 — final integration validation

This report covers the original sensor foundations request and the additional IMU requirement. Measurements below were taken on 17 December 2026 on this machine using Godot 4.7.1, the GL Compatibility renderer and the default 120 Hz physics configuration. They are observations, not guaranteed maximums. The earlier gaps have been addressed and revalidated as described below; the simulator limitations remain explicit.

## LiDAR independence and the 7 Hz result

LiDAR acquisition now writes to its own 64-scan bounded queue on the physics timeline; the normal Python source obtains those scans via `sensor_samples`, independent of the camera packet or `frame_post_draw`. The old copy bundled in an EVT5 packet remains for compatibility and is ignored by the normal source. Each scan has its own identity, acquisition time and frame. A full queue discards the oldest scan. A failed response after queue consumption can lose samples; sequence gaps expose losses.

A previous 7 Hz observation used an explicitly configured `lidar_hz: 7`; this was not the default and does not establish a performance ceiling. Repeating that configuration in headless mode produced 7.01 Hz on simulation timestamps with no observed gaps. At the default 10 Hz, headless runs with cameras enabled and disabled each received 82 contiguous scans at 10.00 Hz over about 8.3 simulated seconds. Their IMU and encoder frequencies were respectively 100.08 Hz and 100.04 Hz in simulation time, with no gaps. Headless rendering supplies no camera images in either run; this comparison tests whether camera enable flags affect the other sensors' acquisition, not graphical performance.

## Complete match — all sensors enabled

The match reached `ended=true` at exactly 100.0 s simulation time in 100.372 s elapsed wall time (0.9963 simulation seconds per wall second). This run issued repeated low-speed forward commands; it did not attempt a match strategy. All first sequences were 0; each last sequence matched the expected count minus one. No sequence gaps, duplicates or camera receiver-queue drops were observed.

| Sensor | Samples | Acquisition Hz, from received timestamps | Delivery Hz, wall time | Gaps | Latency p50 / p95 / p99 / max, ms |
| --- | ---: | ---: | ---: | ---: | --- |
| Central camera | 3,000 | 30.00 | 30.04 | 0 | 13.23 / 16.03 / 17.31 / 22.61 |
| Lateral camera | 3,000 | 30.00 | 30.04 | 0 | 13.23 / 16.04 / 17.32 / 22.61 |
| Robot camera | 3,000 | 30.00 | 30.04 | 0 | 13.24 / 16.04 / 17.32 / 22.61 |
| LiDAR | 1,000 | 10.00 | 10.01 | 0 | 13.60 / 17.13 / 22.44 / 31.70 |
| Encoders | 10,000 | 100.01 | 100.16 | 0 | 24.86 / 34.34 / 38.71 / 52.48 |
| IMU | 10,000 | 100.01 | 100.16 | 0 | 24.87 / 34.34 / 38.71 / 52.48 |

Latency is acquisition-to-Python-consumer time using a minimum-RTT monotonic clock-offset estimate; uncertainty at synchronization was approximately 1.58 ms, assuming stable clocks and symmetric delay. Percentiles use the nearest observed rank. Delivery rates are computed over each sensor's first-to-last received wall timestamp, so they can be slightly higher than the match-wide average. Raw data and the other runs are in `validation/results/`; the harness is `validation/run_sensor_validation.py`.

### Final rerun after acceptance fixes

The full match was repeated after the configuration, frame and client changes. It ended at 100.0 simulated seconds in 100.47 wall seconds (0.995× real time). Each camera delivered 2,999 of 3,000 scheduled images, with one sequence gap per camera; the receiver queue reported zero drops. LiDAR delivered 1,000 scans and both IMU and encoder streams delivered 10,000 samples without observed gaps. Camera latency p50/p95/p99 was approximately 13.3/16.1/17.7 ms; LiDAR 13.6/16.7/18.8 ms; encoder and IMU 23.2/34.3/38.9 ms. Clock uncertainty was 1.66 ms. The raw final run is `validation/results/match-100s-final.json`.

A non-default 320×240 graphical run verified the actual decoded JPEG size, calibration resolution and reordered lateral wheel tick signs; `tests/configuration.gd` separately checks configured chassis collision dimensions, jaw opening and focal length. These are configuration checks, not a second 100-second run at that resolution.

## Slow consumer and queue behavior

With all cameras enabled and an artificial 50 ms delay **per delivered measurement**, monitoring stopped the match workload after 16.03 simulated seconds, but the client took 64.44 s wall time to finish yielding already-fetched batches. The camera receiver discarded 470 packets; each camera had 468 gaps between the few received sequence numbers. Encoders and IMU each showed 68 gaps between received sequence numbers. The observed p95 latencies were about 48.5 s for cameras, 26.2 s for encoders, 53.6 s for IMU and 60.4 s for LiDAR. These intentionally overloaded observations are not normal-operation latency. Batches can remain in the application iterator and become stale; the source does not guarantee timely delivery to a consumer that stops iterating. The slow-run `simulation_speed` field uses total drain time as its denominator and therefore is not the match's runtime speed.

After the fix, the same 50 ms per measurement stress was repeated with a 12-second stop condition. The client stopped after 12.54 wall seconds; 364 camera packets were dropped and each camera had 133 visible gaps. Acquired batches are now interleaved by timestamp rather than draining one sensor first; p95 latency still reached 10.7–10.9 seconds for LiDAR, IMU and encoders. Thus a slow consumer is bounded and interruptible but is not guaranteed fresh data. Raw results are in `validation/results/slow-consumer-final.json`.

A separate headless test stopped polling for 7.5 s and then read the queues: encoder and IMU queues each held 512 consecutive samples with sequence range 239–750, and LiDAR held 64 consecutive scans with range 11–74. Thus storage was bounded and the discarded earlier observations were detectable by sequence numbers. Queue consumption precedes successful response delivery, so disconnects can also lose data. This test and reconnect/session reset checks are opt-in: `RUN_GODOT_INTEGRATION=1 python3 -m unittest discover -s tests/python -p test_lifecycle_integration.py -v`.

## Gripper geometry and collision

The collision box extends 1 mm beyond each visible jaw face in the horizontal plane. The computed nominal collision gap is 330 mm open and 324 mm closed for a 320 mm stone, so the adjustment preserves clearance in the intended aligned grasp. `gripper_geometry.gd` checks those dimensions. The existing physical manipulation regression passed grasp, lift, retreat and release at all three levels and the blocked-lift case. The obstacle and all-four-rim approach/rotation tests also passed. This validates the tested idealized simulation geometry, not mechanical tolerances or every approach angle.

## Requirement-by-requirement assessment

| Original requirement | Result and evidence / remaining limitation |
| --- | --- |
| 1. Audit existing scripts, assumptions and legacy behavior | Done: `sensor-foundations.md` records legacy exact odometry, render/network timing, units and LiDAR/encoder assumptions. Existing demonstration remains available. |
| 2. Simulation clock, lifecycle, delays and deterministic scenarios | Met within documented simulator limits: physics, scheduled sensors and experimental command watchdog share simulation time; pause, scene reset, termination and bounded drop policies are documented and tested. Rendering and JPEG compression run synchronously, can slow wall time, and physics/rendering are not cross-platform deterministic. No controlled-step mode exists; the tick scheduler is an extension point. Legacy real-time/scripted modes retain their prior clocks. |
| 3. Coordinate frames and transforms | Met: world, robot, optical camera, LiDAR, IMU and all four named wheel frames are documented. 3-D translation/rotation round trips and wheel-frame transforms are tested; the dynamic camera extrinsics are supplied by calibration. |
| 4. Versioned contracts | Done for the implemented simulation interface: Python contracts carry version, identifier, sequence, acquisition time, frame and validity; camera payload/calibration, encoder ticks, LiDAR timing/ranges/validity and commands are represented. IMU contract carries angular velocity and specific force without pose. EVT5 and the JSON bridge are transport adapters, rather than a single common binary format. No intensity is fabricated. |
| 5. Scheduling | Done for the tested settings: individual cameras, LiDAR, encoder and IMU can be enabled and scheduled independently up to physics rate. A skipped camera sample is not represented as a new one. The normal client consumes LiDAR separately and does not turn a repeated camera-packet copy into another scan. Camera acquisition requires rendering; headless tests cover non-rendering sensors. |
| 6. Ground-truth isolation | Met: normal experimental responses omit exact odometry and tests reject it; opt-in evaluation reports robot pose/velocity, opponent position and orientation, stones and events. Legacy match mode intentionally retains exact pose under `odometry`. |
| 7. Python sensor/actuator interfaces | Done for the implemented experimental adapter and protocols; hardware/replay are extension points, not implemented drivers. Encoder, IMU and LiDAR polling is independent of the camera receiver. A stalled or slow application iterator can still delay all consumption. |
| 8. Structured configuration | Met for the simulation parameters: sensor rates/enables, chassis collision dimensions, jaw dimensions/openings, wheel radius/spacing and output ordering, camera resolution/mounts, IMU mount, LiDAR height, encoder ticks and seed are configurable. Other visual and gripper details remain simplified. Hardware values are provisional. |
| 9. End-to-end demonstration | Done for the tested graphical run: three cameras, LiDAR, encoders and IMU, calibrations, metadata, command, timing and sequence statistics are exposed without exact pose. Headless runs intentionally exclude camera images. |
| 10. Tests and validation | Met for the requested automated and end-to-end checks: contracts, 3-D transforms, camera calibration, scheduling, identities, LiDAR, encoder signs, IMU, lifecycle, gripper and regression checks were run. The complete match, camera-disabled and backpressure measurements are above. Network-failure and cross-platform coverage is not exhaustive. |
| Additional six-axis IMU | Done for the idealized baseline and listed tests: configurable mount and 100 Hz default, gravity and signs documented, actual chassis transforms used, paused/reset/blocked motion tested. Finite-difference impulses may be missed; initial velocity is assumed zero. No noise, bias, fusion or slip detection is claimed. |

## Acceptance criteria

1. **Met:** versioned transport-independent Python contracts are represented by documented Godot EVT5/JSON adapters; multiple wire formats remain an implementation detail.
2. **Met for delivered measurements:** each new-interface measurement has an acquisition timestamp and frame; per-point LiDAR timing reflects the instantaneous idealized scan.
3. **Met:** all three cameras, LiDAR, ideal encoders and IMU are accessible in the graphical integration test.
4. **Met with limits:** acquisition is scheduled independently of network consumption; bounded queues drop old observations, and camera rendering remains synchronous with the simulation.
5. **Met for the normal experimental interface:** no exact robot pose is exposed; evaluation is opt-in. The legacy API is explicitly excluded from this claim.
6. **Met:** sensor mounts, wheel frames and configurable geometry are documented and tested; the simplified visual model and provisional hardware values remain limitations.
7. **Met within tested scenarios:** existing regression suite and manipulation scenarios pass; no claim is made for all scenes or platforms.
8. **Met:** the graphical Python demonstration and full 100-second run succeeded.
9. **Met:** the requested executed checks pass; non-default configuration, 3-D transform, headless and graphical integration results are documented. Coverage is not exhaustive across platforms.
10. **Met with limits:** contracts, scheduler, adapters and IMU effect hook provide extension points. Synchronous rendering and simplified mechanics remain technical debt.

The requested acceptance checks have been completed. Recommended next work: improve freshness for slow consumers and decouple rendering/compression from physics without mislabeling repeated frames; expand testing across renderers and platforms. Advanced realism, recording/replay, fusion and navigation remain out of scope.

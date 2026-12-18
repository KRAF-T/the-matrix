# Dual camera and headless checks

These checks cover the current experimental implementation, not the full match acceptance criteria.

- Graphical loopback test: both teams received valid JPEG frames from their own `robot` and `lateral` cameras with matching session and calibration IDs. With `central_camera_owner` set to `yellow` and then `blue`, the assigned team received the central image and the other did not. Default ownership hides it from both. The five physical match cameras were exercised across these configurations.
- Graphical high-resolution check: the blue lateral camera delivered a 4624 × 3472 JPEG and matching calibration while the other private cameras also delivered. This checks delivery, not sustained 10 Hz or image quality.
- Geometry test: lateral mounts are related by a 180° world rotation, camera extrinsics have positive unit determinant, both onboard mounts agree in their respective robot-base frames, and the blue Hawkeye viewport and intrinsic dimensions match its calibration.
- Headless dual idle match: 100 simulated seconds completed in 53.11 wall seconds (1.88 simulated seconds per wall second) on this host. Sampled peak process RSS was 171,984 KiB and mean sampled process CPU was 102.35%. Each controller received 10,000 encoder samples, 10,000 IMU samples and 1,000 LiDAR scans; no internal sequence gaps were observed. See `validation/results/dual-headless-current.json` and reproduce with `PYTHONPATH=. python3 validation/benchmark_dual_headless.py --output /tmp/dual-headless.json`.

Headless rendering produced no camera frames. The match was unrecorded and the controllers were idle. No completion barrier was used, so terminal losses cannot be independently ruled out. CPU and memory figures are sampled process statistics on one run. Complete recording throughput, moving-controller performance, high-resolution sustained delivery, camera loss statistics, and replay remain unvalidated.

Shared-central test: with `central_camera_owner` set to `both`, both graphical
clients received the same JPEG bytes, sequence number and acquisition timestamp
for common observations. A bounded-slot regression checks overwrite accounting,
and a short graphical diagnostic capture stores the shared image only once.
This validates best-effort fan-out, not lossless delivery or slow-client
throughput.

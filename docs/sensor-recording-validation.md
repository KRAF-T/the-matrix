# Prototype validation status

A graphical Godot instance on isolated ports recorded one full match on this
machine. The default configuration enabled all six streams; the simulator ran
with `--sensor-foundations --clean --evaluation`, and the recorder sent drive
commands. The 100.0-second acquisition interval produced 3,000 frames per
camera, 10,000 IMU samples, 10,000 encoder samples, and 1,000 LiDAR scans.
Each sensor's first sequence was 0 and its final sequence was count minus one;
no sequence discontinuities or receiver packet drops were reported. The SQLite
file was 438,206,464 bytes; the separate ground-truth file was 4,047,863 bytes,
with 472 truth samples and 472 command records. The large session is not in Git.

The simulator was stopped before replay. Two offline runs of the example
processed all 30,000 observations and produced SHA-256
`ac702c83fdf5e3c3dbcc69856859d5b32626f078be4b4775bd9f876455133722`.
One replay took 5.80 seconds wall time (about 5,170 observations/s); this
includes deserialization and example processing. A point-in-time RSS reading
showed 29,408 KiB for the recorder and 290,208 KiB for Godot; these are not
peak measurements. The payload/checksum/index/sequence validator took 2.29 s
and returned only `session is incomplete`.

The observed match counts and sequences match the expected nominal schedules,
but the transport does not expose a lossless end-to-end completion barrier or
source-side accounting. The recorder therefore deliberately marks simulator
sessions incomplete. These numbers do not establish guaranteed losslessness,
recording throughput limits, peak memory, or correctness on other configurations.

`python3 -m unittest discover -s tests/python -v`: 19 tests run, 17 passed,
2 simulator integration tests skipped. Tests cover serialization including JPEG
bytes, replay ordering/filtering/repeatability, interrupted and gapped sessions,
count snapshot integrity, freshness counters, and ground-truth isolation.
Disabled-sensor and slow-consumer behavior still require end-to-end simulator
validation. Exact input-to-recording JPEG and calibration equality was tested
with contracts, not separately instrumented at the live transport boundary.

# Dual-robot match: draft implementation status

This branch is experimental and does not meet DUAL-ROBOT-MATCH-001 acceptance criteria. Do not use it as an isolated competition environment.

It incorporates the perception-driven experimental implementation. Two loopback command endpoints can drive separate robots, with separate grippers and sensor queues. Blue now has its own instance of the configured drivetrain dynamics and integrates wheel positions from its own simulated motor speeds; its IMU effects use a distinct random stream. A contention test exercises exclusive stone acquisition and handoff. Both robots still use the same drivetrain configuration, and blue's collision response, encoder degradation and LiDAR degradation are not equivalent to yellow's. The two endpoints are not an authentication or security boundary.

Outstanding work includes a supervisor and two-controller readiness barrier; private camera and sensor ownership enforcement; five cameras and independently configured sensors; shared session and sensor identities; complete dual recording and replay with barriers and backpressure; team-coordinate SDK and starter project; developer guide; and the full integrated validation and benchmarks. Evaluation access on the first endpoint is available when explicitly enabled and must be separated from competing controllers. Current dual mode can be started by either controller and is not suitable for competition.

The perception-driven validation report describes earlier trials before these changes. It does not validate the current branch or demonstrate complete recording, isolation, or parity.

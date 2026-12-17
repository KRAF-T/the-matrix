extends SceneTree

func _initialize() -> void:
	var motor = load("res://drivetrain.gd").new()
	var kinematics = load("res://mecanum.gd")
	var wheels: PackedFloat32Array = kinematics.wheel_speeds(0.4, 0.1, 0.2, 0.042, 0.2135, 0.5)
	var expected: Vector3 = kinematics.body_velocity(wheels, 0.042, 0.2135)
	var ideal: Vector3 = motor.advance(wheels, 1.0 / 120.0, 0.042, 0.2135)
	assert(ideal.distance_to(expected) < 0.00001)
	motor.configure({"acceleration_rad_s2": 10.0, "lateral_slip": 0.5})
	motor.actual.fill(0.0)
	var slipped: Vector3 = motor.advance(wheels, 0.01, 0.042, 0.2135)
	assert(absf(motor.actual[0]) <= 0.101)
	assert(slipped.length() < ideal.length())
	motor.configure({"blocked": true})
	var blocked: Vector3 = motor.advance(wheels, 0.01, 0.042, 0.2135)
	assert(blocked == Vector3.ZERO and absf(motor.actual[0]) > 0.0)
	motor.configure({"blocked": true, "stall_when_blocked": true})
	motor.advance(wheels, 0.01, 0.042, 0.2135)
	assert(motor.actual[0] == 0.0)
	var imu1 = load("res://imu.gd").new()
	var imu2 = load("res://imu.gd").new()
	var settings := {"gyro_noise": 0.01, "accel_noise": 0.1, "gyro_walk": 0.001, "accel_bias": [0.1, 0.0, 0.0]}
	imu1.configure_effects(settings, 42)
	imu2.configure_effects(settings, 42)
	for i in range(100):
		assert(imu1.advance(Transform3D.IDENTITY, 0.01) == imu2.advance(Transform3D.IDENTITY, 0.01))
	print("Dynamics: ideal kinematics, acceleration, slip, blockage, stall and seeded IMU verified")
	quit()

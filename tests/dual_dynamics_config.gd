extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	assert(arena.other_encoder_hz == 50 and arena.other_imu_hz == 20)
	assert(arena.other_encoder_rng.seed == 31)
	assert(arena.other_imu_model.rng.seed == 32)
	assert(float(arena.other_drivetrain.config.acceleration_rad_s2) == 1.0)
	arena.match_started = true
	arena.remote_drive = Vector3(0, .5, 0)
	arena.other_drive = Vector3(0, .5, 0)
	arena.remote_deadline = 1.0
	arena.other_deadline = 1.0
	for i in range(24):
		await physics_frame
	assert(absf(arena.drivetrain.actual[0]) > absf(arena.other_drivetrain.actual[0]) + 1.0)
	assert(not arena.encoder_samples.is_empty() and arena.other_encoder_samples.is_empty())
	assert(not arena.other_imu_samples.is_empty())
	assert(arena.other_sensor_scheduler.sensors.imu.sequence < arena.sensor_scheduler.sensors.imu.sequence)
	assert(arena.other_sensor_scheduler.sensors.wheel_encoders.sequence < arena.sensor_scheduler.sensors.wheel_encoders.sequence)
	assert(absf(arena.other_imu_samples.back().angular_velocity_rad_s[2] - .4) < .01)
	print("Blue drivetrain, encoder and IMU overrides applied independently")
	arena.queue_free()
	quit()

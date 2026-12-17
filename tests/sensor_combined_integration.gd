extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	for id in ["camera_central", "camera_lateral", "camera_robot"]:
		arena.sensor_scheduler.sensors[id].enabled = false
	for stone in arena.stones:
		stone.collision_layer = 0
	arena.other_robot.collision_layer = 0
	arena.robot.global_position = Vector3.ZERO
	arena.drivetrain.configure({"lateral_slip": 0.6})
	arena.match_started = true
	arena.remote_drive = Vector3.ZERO
	arena.remote_deadline = 100.0
	for i in range(20):
		await physics_frame
	arena.remote_drive = Vector3(1, 0, 0)
	for i in range(100):
		await physics_frame
	var truth: Dictionary = arena.evaluation_state()
	var inferred: float = truth.wheel_inferred_body_velocity[0]
	var actual: float = truth.actual_body_velocity[0]
	assert(absf(inferred) > 0.05 and absf(actual) > 0.05 and absf(actual) < absf(inferred) * 0.6)
	assert(arena.encoder_samples.size() > 0 and arena.imu_samples.size() > 0)
	var max_horizontal_acceleration := 0.0
	for sample in arena.imu_samples:
		max_horizontal_acceleration = maxf(max_horizontal_acceleration, absf(float(sample.specific_force_m_s2[1])))
	assert(max_horizontal_acceleration > 0.1)
	var imu: Dictionary = arena.imu_samples.back()
	assert(imu.metadata.frame_id == "imu" and imu.specific_force_m_s2.size() == 3)
	assert(not imu.has("position"))
	assert(arena.lidar_samples.size() > 0)
	var scan: Dictionary = arena.lidar_samples.back()
	assert(scan.end_time_s > scan.start_time_s)
	assert(scan.point_time_offsets_s.size() == scan.distances_m.size())
	assert(scan.point_time_offsets_s.back() > scan.point_time_offsets_s.front())
	print("Combined sensors: wheel inferred %.4f, chassis %.4f, %d IMU samples, rolling scan %.4f s" % [inferred, actual, arena.imu_samples.size(), scan.end_time_s - scan.start_time_s])
	quit()

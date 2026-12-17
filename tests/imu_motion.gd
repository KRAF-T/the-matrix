extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	# Isolate the chassis and table rim from unrelated scene objects.
	for stone in arena.stones:
		stone.collision_layer = 0
	arena.other_robot.collision_layer = 0
	# Reinitialize at a known stationary pose near the front wall.
	arena.robot.global_position = Vector3(0, 0, -0.5)
	arena.robot.rotation.y = 0
	arena.imu_model.reset(arena.robot.global_transform)
	arena.match_started = true
	arena.remote_drive = Vector3(0, 1, 0)
	arena.remote_deadline = 100.0
	var saw_acceleration := false
	for i in range(160):
		await physics_frame
		if arena.imu_current.size() > 0 and absf(arena.imu_current.specific_force_m_s2.x) > 0.1:
			saw_acceleration = true
	var position: Vector3 = arena.robot.global_position
	for i in range(10):
		await physics_frame
	var force: Vector3 = arena.imu_current.specific_force_m_s2
	var gyro: Vector3 = arena.imu_current.angular_velocity_rad_s
	if not saw_acceleration or arena.robot.global_position.distance_to(position) > 0.001 or absf(force.x) > 0.05 or gyro.length() > 0.05:
		push_error("IMU blocked motion invalid: acceleration %s, force %s, gyro %s" % [saw_acceleration, force, gyro])
		quit(1)
		return
	if absf(force.z - arena.imu_gravity) > 0.02:
		push_error("Incorrect stationary specific force: %s" % force)
		quit(1)
		return
	# Rotate freely and verify the gyro reports positive left yaw.
	arena.robot.global_position = Vector3(0, 0, 0)
	arena.robot.rotation.y = 0
	arena.imu_model.reset(arena.robot.global_transform)
	arena.remote_drive = Vector3(0, 0, 1)
	var max_yaw := 0.0
	for i in range(60):
		await physics_frame
		max_yaw = maxf(max_yaw, arena.imu_current.angular_velocity_rad_s.z)
	if max_yaw < 0.1:
		push_error("IMU did not observe positive chassis yaw: %s" % max_yaw)
		quit(1)
		return
	var before: int = arena.imu_samples.size()
	arena.paused = true
	for i in range(5):
		await physics_frame
	if arena.imu_samples.size() != before:
		push_error("IMU acquired while paused")
		quit(1)
		return
	print("IMU physical motion: acceleration, wall stop, yaw, gravity and pause verified.")
	quit()

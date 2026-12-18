extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	if not arena.dual_robot or arena.other_gripper == null:
		push_error("Dual robot initialization failed")
		quit(1)
		return
	arena.match_started = true
	var initial: Vector3 = arena.other_robot.position
	arena.other_drive = Vector3(0, 0.5, 0)
	arena.other_deadline = arena.simulation_time + 0.5
	for i in range(90):
		await physics_frame
	var stopped: Vector3 = arena.other_robot.position
	if arena.sensor_mode:
		if arena.other_encoder_samples.is_empty() or arena.other_imu_samples.is_empty() or arena.other_lidar_samples.is_empty():
			push_error("Second robot did not produce all non-camera sensor samples")
			quit(1)
			return
		var encoder: Dictionary = arena.other_encoder_samples.back()
		if encoder.metadata.session_id != arena.sensor_session_id + "-blue" or encoder.cumulative_ticks[0] == 0:
			push_error("Second robot encoder sample is not independent")
			quit(1)
			return
	if stopped.distance_to(initial) < 0.03:
		push_error("Second robot did not move")
		quit(1)
		return
	for i in range(30):
		await physics_frame
	if stopped.distance_to(arena.other_robot.position) > 0.002:
		push_error("Second robot watchdog failed")
		quit(1)
		return
	print("Second robot movement %.3f m; watchdog stopped it" % stopped.distance_to(initial))
	arena.remote_drive = Vector3(0, 1, 0)
	arena.other_drive = Vector3(0, 1, 0)
	arena.simulation_time = 100.0
	await physics_frame
	await physics_frame
	if not arena.match_ended or arena.match_end_reason != "duration_elapsed" or arena.remote_drive != Vector3.ZERO or arena.other_drive != Vector3.ZERO:
		push_error("Match termination must stop both robot commands")
		quit(1)
		return
	quit(0)

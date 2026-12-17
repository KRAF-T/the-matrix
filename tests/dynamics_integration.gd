extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	for stone in arena.stones:
		stone.collision_layer = 0
	arena.other_robot.collision_layer = 0
	arena.robot.global_position = Vector3.ZERO
	arena.match_started = true
	arena.remote_drive = Vector3(1, 0, 0)
	arena.remote_deadline = 100.0
	for i in range(120):
		await physics_frame
	var truth: Dictionary = arena.evaluation_state()
	var wheel_speed: Array = truth.actual_wheel_rad_s
	assert(absf(wheel_speed[0]) > 1.0)
	assert(arena.encoder_samples.size() > 0 and arena.imu_samples.size() > 0)
	assert(arena.encoder_samples.back().cumulative_ticks[0] != 0)
	assert(not arena.imu_samples.back().has("position"))
	assert(truth.has("actual_body_velocity") and truth.has("wheel_inferred_body_velocity"))
	print("Dynamics integration: profile samples and evaluation-only truth verified")
	quit()

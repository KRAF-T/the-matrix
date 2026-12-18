extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.encoder_settings["drop_probability"] = 1.0
	arena.other_encoder_settings["drop_probability"] = 1.0
	arena.dynamics_profile.imu["latency_s"] = 0.5
	arena.other_dynamics_profile.imu["latency_s"] = 0.5
	arena.match_started = true
	for i in range(24):
		await physics_frame
	var ok: bool = arena.encoder_samples.is_empty() and arena.other_encoder_samples.is_empty()
	ok = ok and arena.imu_samples.is_empty() and arena.other_imu_samples.is_empty()
	arena.encoder_settings["drop_probability"] = 0.0
	arena.other_encoder_settings["drop_probability"] = 0.0
	for i in range(65):
		await physics_frame
	ok = ok and not arena.encoder_samples.is_empty() and not arena.other_encoder_samples.is_empty()
	ok = ok and not arena.imu_samples.is_empty() and not arena.other_imu_samples.is_empty()
	if not ok:
		push_error("Dual encoder drops or IMU delivery latency differ")
	arena.queue_free()
	quit(0 if ok else 1)

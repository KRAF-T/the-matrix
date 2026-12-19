extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	var calibrations: Dictionary = arena.sensor_calibrations()
	assert(calibrations.size() == 4 and calibrations.has("central_blue"))
	var robot_cal: Dictionary = calibrations.robot
	var expected_focal: float = 360.0 / (2.0 * tan(deg_to_rad(arena.cameras[3].fov) / 2.0))
	assert(absf(robot_cal.intrinsic_matrix[0][0] - expected_focal) < 0.0001)
	assert(robot_cal.parent_frame == "robot_base")
	assert(calibrations.central.parent_frame == "world")
	arena.match_started = true
	arena.remote_drive = Vector3(0, 1, 0)
	arena.remote_deadline = Time.get_ticks_msec() / 1000.0 + 10.0
	for i in range(120):
		await physics_frame
	assert(arena.encoder_samples.size() >= 98 and arena.encoder_samples.size() <= 100)
	var last: Dictionary = arena.encoder_samples.back()
	for ticks in last.cumulative_ticks:
		assert(ticks > 0)
	assert(last.metadata.sequence == arena.encoder_samples.size() - 1)
	var before: int = arena.encoder_samples.size()
	arena.paused = true
	for i in range(5):
		await physics_frame
	assert(arena.encoder_samples.size() == before)
	arena.paused = false
	for i in range(650):
		await physics_frame
	assert(arena.encoder_samples.size() == arena.ENCODER_QUEUE_LIMIT)
	assert(arena.encoder_samples.front().metadata.sequence > 0)
	print("Encoder acquisition: %d initial samples, signs, pause and bounded queue verified." % before)
	quit()

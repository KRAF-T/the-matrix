extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	if not arena.dual_robot or not arena.sensor_mode:
		push_error("Dual sensor mode required")
		quit(1)
		return
	arena.other_drivetrain.configure({"acceleration_rad_s2": 1.0, "deceleration_rad_s2": 1.0})
	arena.match_started = true
	arena.other_drive = Vector3(0, 1, 0)
	arena.other_deadline = 1.0
	for i in range(12):
		await physics_frame
	var speed: float = absf(arena.other_drivetrain.actual[0])
	var ok: bool = speed > 0.02 and speed < 0.2 and absf(arena.drivetrain.actual[0]) < 0.0001
	ok = ok and absf(arena.other_encoder_angles[0]) > 0 and absf(arena.other_encoder_angles[0]) < 0.02
	if not ok:
		push_error("Blue drivetrain must use its own acceleration-limited motor state and encoders")
	arena.queue_free()
	quit(0 if ok else 1)

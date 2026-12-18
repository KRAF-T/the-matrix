extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	assert(arena.dual_idle_opponent and arena.controller_ready[1])
	assert(arena.other_bridge == null and arena.other_stream == null)
	var start: Vector3 = arena.other_robot.global_position
	arena.match_started = true
	arena.remote_drive = Vector3(0, .5, 0)
	arena.remote_deadline = 2.0
	for i in range(120):
		await physics_frame
	assert(arena.other_robot.global_position.distance_to(start) < .001)
	assert(arena.other_encoder_angles == PackedFloat64Array([0.0, 0.0, 0.0, 0.0]))
	print("Idle opponent remains stationary during the active match")
	arena.queue_free()
	quit()

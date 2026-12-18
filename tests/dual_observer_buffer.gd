extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	arena.observe_dual = true
	for sequence in range(arena.OBSERVATION_QUEUE_LIMIT + 3):
		arena.observe("yellow", "command", {"sequence": sequence})
	assert(arena.observation_queue.size() == arena.OBSERVATION_QUEUE_LIMIT)
	assert(arena.observation_drops == 3)
	assert(arena.observation_queue[0].value.sequence == 3)
	assert(arena.observation_queue.back().value.sequence == arena.OBSERVATION_QUEUE_LIMIT + 2)
	arena.observation_queue.clear()
	var sample := {"metadata": {"sensor_id": "imu", "sequence": 0, "session_id": "wire"}}
	arena.observe("blue", "measurement", sample)
	assert(arena.observation_queue[0].value.metadata.owner_id == "blue")
	assert(arena.observation_queue[0].value.metadata.match_session_id == arena.sensor_session_id)
	assert(not sample.metadata.has("owner_id"))
	print("Observer queue is bounded, counts loss, and does not mutate robot measurements")
	arena.queue_free()
	quit()

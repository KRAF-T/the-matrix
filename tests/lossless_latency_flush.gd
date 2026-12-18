extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	arena.observe_dual = true
	arena.observe_lossless = true
	for i in range(1200):
		arena.pending_imu.append({"metadata": {"sensor_id": "imu", "sequence": i, "session_id": "wire"}, "_deliver_at": 101.0})
	arena.other_pending_lidar.append({"due": 101.0, "scan": {"metadata": {"sensor_id": "lidar", "sequence": 0, "session_id": "other"}}})
	arena.finish_match("duration_elapsed")
	assert(arena.observation_finalizing and not arena.observation_terminal)
	assert(arena.observation_queue.size() == arena.OBSERVATION_PAUSE_AT)
	assert(arena.pending_imu.size() == 305)
	arena.remove_observations(500)
	assert(arena.observation_terminal and not arena.observation_finalizing)
	assert(arena.pending_imu.is_empty() and arena.other_pending_lidar.is_empty())
	var seen := 500
	for item in arena.observation_queue:
		if item.kind == "measurement" and item.owner == "yellow":
			assert(item.value.metadata.sequence == seen - 1)
			assert(not item.value.has("_deliver_at"))
			seen += 1
	assert(seen == 1201)
	print("Delayed terminal observations drain under backpressure")
	arena.queue_free()
	quit()

extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.match_started = true
	arena.simulation_time = 99.7
	for i in range(150):
		if arena.match_ended:
			break
		await create_timer(.1, true).timeout
	assert(arena.match_ended and arena.match_end_reason == "duration_elapsed")
	assert(arena.observation_error.is_empty())
	var seen := {}
	for item in arena.observation_queue:
		if item.kind == "measurement" and item.value.has("camera_id"):
			seen[item.owner + ":" + item.value.camera_id] = true
			var camera_settings: Dictionary = arena.other_camera_settings if item.owner == "blue" else arena.camera_settings_by_id
			var expected_dimensions: Array = camera_settings[item.value.camera_id].resolution_px
			assert(item.value.width == int(expected_dimensions[0]) and item.value.height == int(expected_dimensions[1]))
			var image := Marshalls.base64_to_raw(item.value.image.base64)
			assert(image.size() > 4 and image[0] == 255 and image[1] == 216)
	assert(seen.size() == 5)
	assert(seen.has("shared:central"))
	arena.remove_observations(arena.observation_queue.size())
	var barrier: Dictionary = arena.observation_barrier()
	assert(not barrier.is_empty())
	var cameras := 0
	for entry in barrier.expected:
		if entry.sensor in ["central", "lateral", "robot"]:
			cameras += 1
	assert(cameras == 5)
	print("Five camera streams captured and accounted at match end")
	arena.queue_free()
	quit()

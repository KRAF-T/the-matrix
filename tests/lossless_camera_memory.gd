extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	arena.observe_dual = true
	arena.observe_lossless = true
	var image := PackedByteArray()
	image.resize(7 * 1024 * 1024)
	var value := {"metadata": {"sensor_id": "robot", "sequence": 0, "session_id": "wire"},
		"camera_id": "robot", "image": {"base64": Marshalls.raw_to_base64(image)}}
	arena.observe("yellow", "measurement", value)
	arena.observe("blue", "measurement", value)
	assert(arena.observation_camera_bytes > arena.OBSERVATION_CAMERA_RESUME_BYTES)
	arena.observation_paused = true
	arena.observation_deadline_us = Time.get_ticks_usec() + 30000000
	paused = true
	arena.resume_observation()
	assert(paused and arena.observation_paused)
	arena.remove_observations(1)
	arena.resume_observation()
	assert(not paused and not arena.observation_paused)
	arena.remove_observations(1)
	assert(arena.observation_camera_bytes == 0)
	var stream = preload("res://camera_stream.gd").new()
	root.add_child(stream)
	stream.observation_camera_callback = func(_descriptor, _jpeg): pass
	stream.capturing = true
	stream.disconnect_client()
	assert(stream.capturing)
	stream.observation_camera_callback = Callable()
	stream.disconnect_client()
	assert(not stream.capturing)
	stream.queue_free()
	var failing = preload("res://tests/fixtures/failing_camera_stream.gd").new()
	root.add_child(failing)
	failing.sources.append(Camera3D.new())
	failing.stream_camera_ids = ["robot"]
	failing.capture_sequences = {"robot": 0}
	failing.physical_outputs = [null]
	failing.viewports.append(SubViewport.new())
	failing.observation_camera_failure = arena.abort_observation
	arena.match_started = true
	failing.collect_versioned_frame()
	assert(arena.observation_error == "camera JPEG encoding failed")
	assert(arena.match_ended and arena.match_end_reason == "observer_failure")
	failing.sources[0].free()
	failing.viewports[0].free()
	failing.queue_free()
	print("Camera byte accounting, viewer disconnect and encoding failure verified")
	arena.queue_free()
	quit()

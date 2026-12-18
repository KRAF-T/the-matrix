extends SceneTree

var failure := ""

func on_failure(reason: String) -> void:
	failure = reason

func _initialize() -> void:
	call_deferred("run_checks")

func run_checks() -> void:
	var stream = load("res://camera_stream.gd").new()
	root.add_child(stream)
	stream.process_mode = Node.PROCESS_MODE_ALWAYS
	stream.lossless_recording = true
	stream.recording_cameras_enabled = true
	stream.recording_failure_callback = on_failure
	paused = true
	stream.capturing = true
	stream.pending = PackedByteArray([1, 2, 3])
	stream.recording_deadline_us = 1
	stream._process(0.0)
	assert(failure == "camera capture or delivery timed out")
	assert(stream.recording_terminal and paused)
	assert(stream.recording_deadline_us == 0 and not stream.capturing and stream.pending.is_empty())
	stream.queue_free()
	stream = load("res://camera_stream.gd").new()
	root.add_child(stream)
	stream.lossless_recording = true
	stream.recording_cameras_enabled = true
	stream.recording_failure_callback = on_failure
	failure = ""
	stream.capturing = true
	stream.disconnect_client()
	assert(failure == "camera client disconnected")
	assert(stream.recording_terminal and paused and not stream.capturing)
	stream.queue_free()
	stream = load("res://camera_stream.gd").new()
	root.add_child(stream)
	stream.lossless_recording = true
	stream.recording_cameras_enabled = true
	stream.recording_terminal = true
	stream.latest_sequence = 1
	stream.delivered_sequence = 1
	stream.finish_recording_delivery()
	assert(paused)
	stream.recording_terminal = false
	stream.finish_recording_delivery()
	assert(not paused)
	stream.queue_free()
	stream = load("res://camera_stream.gd").new()
	root.add_child(stream)
	stream.recording_cameras_enabled = true
	stream.recording_failure_callback = on_failure
	failure = ""
	stream.disconnect_client()
	assert(failure.is_empty() and not stream.recording_terminal)
	stream.queue_free()
	stream = load("res://tests/fixtures/failing_camera_stream.gd").new()
	root.add_child(stream)
	stream.lossless_recording = true
	stream.recording_cameras_enabled = true
	stream.recording_failure_callback = on_failure
	stream.sources.append(Camera3D.new())
	stream.stream_camera_ids = ["central"]
	stream.capture_sequences = {"central": 0}
	stream.physical_outputs = [null]
	stream.viewports.append(SubViewport.new())
	paused = true
	failure = ""
	stream.collect_versioned_frame()
	assert(failure == "camera JPEG encoding failed")
	assert(stream.recording_terminal and paused and stream.latest_packet.is_empty())
	stream.sources[0].free()
	stream.viewports[0].free()
	print("Recording watchdog, disconnect, encoding failure and terminal pause verified")
	quit()

extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.match_started = true
	arena.enable_lossless_recording()
	arena.stream.capturing = true
	arena.stream.latest_sequence = 1
	arena.stream.delivered_sequence = 0
	var barrier: Dictionary = arena.recording_barrier()
	assert(barrier.session_id == arena.sensor_session_id)
	assert(arena.recording_state == "finalizing" and paused)
	arena.stream.capturing = false
	arena.stream.delivered_sequence = 1
	arena.stream.finish_recording_delivery()
	assert(paused and arena.paused)
	arena.abort_recording("test abort")
	assert(arena.recording_state == "aborted" and paused)
	arena.stream.finish_recording_delivery()
	assert(paused)
	print("Pending capture cannot resume physics after barrier or abort")
	quit()

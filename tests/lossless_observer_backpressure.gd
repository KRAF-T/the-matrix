extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	arena.observe_dual = true
	arena.observe_lossless = true
	arena.match_started = true
	for sequence in range(arena.OBSERVATION_PAUSE_AT):
		arena.observe("yellow", "command", {"sequence": sequence})
	assert(paused and arena.observation_paused)
	assert(arena.observation_drops == 0)
	arena.observation_queue = arena.observation_queue.slice(500)
	arena.resume_observation()
	assert(not paused and not arena.observation_paused)
	while arena.observation_queue.size() < arena.OBSERVATION_QUEUE_LIMIT:
		arena.observe("blue", "command", {})
	assert(paused and arena.observation_drops == 0)
	arena.observe("blue", "command", {})
	assert(arena.observation_error == "observation queue overflow")
	assert(arena.match_ended and arena.match_end_reason == "observer_failure")
	assert(arena.observation_drops == 0 and paused)
	arena.queue_free()
	paused = false
	await process_frame
	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.observe_dual = true
	arena.observe_lossless = true
	arena.observation_paused = true
	arena.observation_deadline_us = 1
	arena.check_observation_timeout()
	assert(arena.observation_error == "observer stalled for 30 wall-clock seconds")
	assert(arena.match_ended and arena.match_end_reason == "observer_failure")
	arena.queue_free()
	print("Nonvisual observer pauses, resumes, and fails closed on overflow or timeout")
	quit()

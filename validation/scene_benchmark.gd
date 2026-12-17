extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	arena.match_started = true
	arena.remote_deadline = 1000000000.0
	arena.remote_drive = Vector3(0, 0.1, 0)
	print("INITIAL ", arena.simulation_time, " ", arena.paused, " ", arena.match_started, " ", arena.match_ended, " ", arena.match_mode)
	var count := 1200
	var start := Time.get_ticks_usec()
	for i in range(count):
		arena._physics_process(1.0 / 120.0)
	var elapsed := Time.get_ticks_usec() - start
	print("FINAL ", arena.simulation_time, " ", arena.match_ended)
	print("SCENE_BENCHMARK ", JSON.stringify({"ticks": count, "elapsed_us": elapsed, "us_per_tick": float(elapsed) / count}))
	quit()

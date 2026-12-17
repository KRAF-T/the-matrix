extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	for id in ["camera_central", "camera_lateral", "camera_robot"]:
		arena.sensor_scheduler.sensors[id].enabled = false
	arena.match_started = true
	while not arena.match_ended:
		await physics_frame
	if arena.simulation_time < 100.0 or arena.rolling_sequence < 990:
		push_error("Complete match or LiDAR acquisition incomplete")
		quit(1)
		return
	print("Complete match: %.3f simulated seconds, %d LiDAR scans; cameras disabled" % [arena.simulation_time, arena.rolling_sequence])
	quit()

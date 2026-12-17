extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	var start := Time.get_ticks_usec()
	for tick in range(1, 121):
		arena.acquire_physical_lidar(float(tick) / 120.0)
	var elapsed := float(Time.get_ticks_usec() - start) / 1000000.0
	print("LiDAR acquisition only: %.3f seconds for %d scans, %d rays and %d proxies" % [elapsed, arena.rolling_sequence, arena.rolling_sequence * 450, arena.lidar_obstacles.size()])
	quit()

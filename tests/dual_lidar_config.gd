extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	assert(arena.lidar_hz == 10 and arena.other_lidar_hz == 5)
	assert(arena.other_lidar_rng.seed == 77)
	assert(float(arena.other_lidar_parameters.distance_noise_m) == .04)
	assert(float(arena.lidar_parameters.distance_noise_m) != .04)
	for tick in range(1, 13):
		var time := float(tick) / 120.0
		arena.acquire_physical_lidar(time)
		arena.acquire_other_lidar(time)
	assert(arena.lidar_samples.size() == 1 and arena.other_lidar_samples.is_empty())
	for tick in range(13, 25):
		arena.acquire_physical_lidar(float(tick) / 120.0)
		arena.acquire_other_lidar(float(tick) / 120.0)
	assert(arena.lidar_samples.size() == 2 and arena.other_lidar_samples.size() == 1)
	print("Blue and yellow LiDAR configurations run at independent rates")
	arena.queue_free()
	quit()

extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	arena.robot.global_transform = Transform3D.IDENTITY
	arena.other_robot.global_transform = Transform3D.IDENTITY
	var wall := Node3D.new()
	root.add_child(wall)
	wall.position = Vector3(0, .39, -1)
	wall.set_meta("lidar_size", Vector3(2, .2, .1))
	var obstacles: Array[Node3D] = [wall]
	arena.lidar_obstacles = obstacles
	arena.lidar_parameters = {"measurement_hz": 4500.0, "latency_s": .05,
		"blind_sectors_rad": [[0.0, .4]], "distance_noise_m": .03,
		"missing_probability": .2, "spurious_probability": .02}
	arena.other_lidar_parameters = arena.lidar_parameters.duplicate(true)
	arena.lidar_rng.seed = 42
	arena.other_lidar_rng.seed = 42
	for tick in range(1, 13):
		arena.acquire_physical_lidar(float(tick) / 120.0)
		arena.acquire_other_lidar(float(tick) / 120.0)
	assert(arena.lidar_samples.is_empty() and arena.other_lidar_samples.is_empty())
	for tick in range(13, 20):
		arena.acquire_physical_lidar(float(tick) / 120.0)
		arena.acquire_other_lidar(float(tick) / 120.0)
	assert(arena.lidar_samples.size() == 1 and arena.other_lidar_samples.size() == 1)
	var yellow: Dictionary = arena.lidar_samples[0]
	var blue: Dictionary = arena.other_lidar_samples[0]
	assert(yellow.distances_m == blue.distances_m)
	assert(blue.distances_m[0] == 0.0)
	assert(absf(blue.end_time_s - .1) < .00001)
	assert(yellow.metadata.session_id != blue.metadata.session_id)
	print("Blue and yellow LiDAR share effects and delivery timing")
	arena.queue_free()
	wall.queue_free()
	quit()

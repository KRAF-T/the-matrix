extends SceneTree

const Lidar = preload("res://lidar.gd")
var arena
var wall: Node3D
var obstacles: Array[Node3D] = []

func _initialize() -> void:
	call_deferred("run")

func reset_scan(parameters: Dictionary, seed_value := 7) -> void:
	arena.lidar_parameters = parameters.duplicate(true)
	arena.lidar_rng.seed = seed_value
	arena.rolling_start = 0.0
	arena.rolling_period = 0.1
	arena.rolling_count = 450
	arena.rolling_sequence = 0
	arena.rolling_distances = PackedFloat32Array()
	arena.rolling_times.clear()
	arena.lidar_samples.clear()
	arena.pending_lidar.clear()
	arena.robot.global_transform = Transform3D.IDENTITY

func acquire(parameters: Dictionary, motion: String, seed_value := 7) -> Dictionary:
	reset_scan(parameters, seed_value)
	wall.position = Vector3(0, 0.39, -1.0)
	for tick in range(1, 13):
		var t := float(tick) / 120.0
		if motion == "translation":
			arena.robot.position.z = -t
		elif motion == "rotation":
			arena.robot.rotation.y = t
		elif motion == "obstacle":
			wall.position.z = -1.0 + t
		arena.acquire_physical_lidar(t)
	return arena.lidar_samples[0]

func run() -> void:
	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	wall = Node3D.new()
	root.add_child(wall)
	wall.position = Vector3(0, 0.39, -1.0)
	wall.set_meta("lidar_size", Vector3(2.0, 0.2, 0.1))
	obstacles = [wall]
	arena.lidar_obstacles = obstacles
	var ideal := {"measurement_hz": 4500.0}
	var static_scan := acquire(ideal, "static")
	var translated := acquire(ideal, "translation")
	var rotated := acquire(ideal, "rotation")
	var moving := acquire(ideal, "obstacle")
	assert(absf(static_scan.distances_m[0] - 0.95) < .001)
	assert(translated.distances_m[449] < static_scan.distances_m[449] - .08)
	assert(moving.distances_m[449] < static_scan.distances_m[449] - .08)
	assert(absf(rotated.distances_m[40] - static_scan.distances_m[40]) > .01)
	# A narrow target crosses the rear-facing ray while the turn is in progress.
	# Compare with the same target held at its initial position.
	reset_scan(ideal)
	wall.set_meta("lidar_size", Vector3(.01, .2, .1))
	wall.position = Vector3(-.015, .39, 1.0)
	for tick in range(1, 13):
		arena.acquire_physical_lidar(float(tick) / 120.0)
	var held: Dictionary = arena.lidar_samples[0]
	reset_scan(ideal)
	for tick in range(1, 13):
		var t := float(tick) / 120.0
		wall.position = Vector3(-.015 + .3 * t, .39, 1.0)
		arena.acquire_physical_lidar(t)
	var crossing: Dictionary = arena.lidar_samples[0]
	assert(held.distances_m[225] == 0.0)
	assert(absf(crossing.distances_m[225] - .95) < .001)
	wall.set_meta("lidar_size", Vector3(2.0, .2, .1))
	var degraded := {"measurement_hz": 4500.0, "distance_noise_m": .03, "missing_probability": .2, "spurious_probability": .02, "blind_sectors_rad": [[0.0, .4]]}
	var noisy := acquire(degraded, "static", 42)
	var repeated := acquire(degraded, "static", 42)
	assert(noisy.distances_m == repeated.distances_m)
	assert(noisy.distances_m[0] == 0.0)
	assert(noisy.distances_m != static_scan.distances_m)
	var low := Node3D.new()
	root.add_child(low)
	low.position = Vector3(0, .15, -.5)
	low.set_meta("lidar_size", Vector3(.3, .3, .1))
	obstacles.push_front(low)
	var high_hit := Lidar.trace(Transform3D.IDENTITY, obstacles, 0, Vector3(0,.39,0), Vector3.ZERO, 12.0)
	var low_hit := Lidar.trace(Transform3D.IDENTITY, obstacles, 0, Vector3(0,.15,0), Vector3.ZERO, 12.0)
	assert(absf(high_hit.distance - .95) < .001)
	assert(absf(low_hit.distance - .45) < .001)
	# Reflectivity can suppress all returns, and latency delays delivery rather
	# than changing acquisition times.
	obstacles.erase(low)
	wall.set_meta("lidar_reflectivity", 0.0)
	var dark := acquire(ideal, "static")
	assert(dark.valid_points.count(true) == 0)
	wall.set_meta("lidar_reflectivity", 1.0)
	reset_scan({"measurement_hz": 4500.0, "latency_s": .05})
	for tick in range(1, 13):
		arena.acquire_physical_lidar(float(tick) / 120.0)
	assert(arena.lidar_samples.is_empty())
	for tick in range(13, 20):
		arena.acquire_physical_lidar(float(tick) / 120.0)
	assert(arena.lidar_samples.size() == 1)
	assert(absf(arena.lidar_samples[0].end_time_s - .1) < .00001)
	reset_scan({"measurement_hz": 4500.0, "rotation_variation": .08})
	for tick in range(1, 121):
		arena.acquire_physical_lidar(float(tick) / 120.0)
	var counts := {}
	for scan in arena.lidar_samples:
		counts[scan.distances_m.size()] = true
	assert(counts.size() > 1)
	var file := FileAccess.open("res://validation/results/lidar-fidelity-scans.json", FileAccess.WRITE)
	file.store_string(JSON.stringify({"ideal": static_scan.distances_m, "degraded": noisy.distances_m, "translated": translated.distances_m, "moving_obstacle": moving.distances_m}))
	print("LiDAR fidelity: geometry, height, seeded effects, robot translation/rotation and moving obstacle passed")
	quit()

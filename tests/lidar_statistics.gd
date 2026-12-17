extends SceneTree

var arena
var target: Node3D
var obstacles: Array[Node3D] = []
const TRIALS := 1000

func _initialize() -> void:
	call_deferred("run")

# First measurement only. Resetting the RNG and world between trials makes the
# individual randomized measurements reproducible without assuming independence
# of adjacent points in one scan.
func sample(seed_value: int, parameters: Dictionary) -> float:
	arena.lidar_parameters = parameters
	arena.lidar_rng.seed = seed_value
	arena.rolling_start = 0.0
	arena.rolling_period = .1
	arena.rolling_count = 450
	arena.rolling_distances = PackedFloat32Array()
	arena.rolling_times.clear()
	arena.acquire_physical_lidar(1.0 / 120.0)
	return arena.rolling_distances[0]

func scan_hits(seed_value: int, parameters: Dictionary) -> int:
	arena.lidar_samples.clear()
	arena.pending_lidar.clear()
	sample(seed_value, parameters)
	for tick in range(2, 13):
		arena.acquire_physical_lidar(float(tick) / 120.0)
	return arena.lidar_samples[0].valid_points.count(true)

func run() -> void:
	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	arena.robot.global_transform = Transform3D.IDENTITY
	target = Node3D.new()
	root.add_child(target)
	target.set_meta("lidar_size", Vector3(20, 1, .01))
	obstacles = [target]
	arena.lidar_obstacles = obstacles
	# The known oblique plane converts the actual beam angle into range. No
	# distance noise or quantization is enabled in the angular experiment.
	target.position = Vector3(0, .39, -2)
	target.rotation.y = PI / 4.0
	var angular_sum := 0.0
	var angular_squared := 0.0
	var angular_max := 0.0
	for seed_value in range(TRIALS):
		var distance := sample(seed_value, {"angular_noise_rad": .02})
		assert(distance > 0)
		var error := acos(clampf((2.0 * cos(PI / 4.0) - .005) / distance, -1.0, 1.0)) - PI / 4.0
		angular_sum += error
		angular_squared += error * error
		angular_max = maxf(angular_max, absf(error))
	var angular_mean := angular_sum / TRIALS
	var angular_std := sqrt(angular_squared / TRIALS - angular_mean * angular_mean)
	assert(absf(angular_mean) < .003 and angular_std > .017 and angular_std < .023)
	target.rotation.y = 0
	target.set_meta("lidar_size", Vector3(1, 1, .1))
	# At a known range, isolate distance noise and quantization from all other effects.
	target.position = Vector3(0, .39, -4.0)
	target.set_meta("lidar_reflectivity", 1.0)
	var distance_sum := 0.0
	var distance_squared := 0.0
	for seed_value in range(TRIALS):
		var measured := sample(seed_value, {"distance_noise_m": .008, "quantization_m": .001})
		assert(measured > 0 and absf(measured * 1000.0 - roundf(measured * 1000.0)) < .001)
		var error := measured - 3.95
		distance_sum += error
		distance_squared += error * error
	var distance_mean := distance_sum / TRIALS
	var distance_std := sqrt(distance_squared / TRIALS - distance_mean * distance_mean)
	assert(absf(distance_mean) < .003 and distance_std > .008 and distance_std < .014)
	var results: Array[Dictionary] = []
	for distance in [1.0, 4.0, 8.0]:
		for reflectivity in [.25, .7, 1.0]:
			target.position = Vector3(0, .39, -distance)
			target.set_meta("lidar_reflectivity", reflectivity)
			var hits := 0
			for seed_value in range(TRIALS):
				if sample(seed_value, {"missing_probability": .02, "range_loss": .15}) > 0:
					hits += 1
			var expected: float = reflectivity * .98 * (1.0 - .15 * (distance - .05) / 12.0)
			var rate := float(hits) / TRIALS
			assert(absf(rate - expected) < .06)
			results.append({"range_m": distance, "reflectivity": reflectivity, "hits": hits, "trials": TRIALS, "observed": rate, "expected": expected})
	# Whole-scan target detection of a 70 mm mast, with all valid beams counted.
	# There are no spurious returns in this part, so any hit belongs to the mast.
	var target_results: Array[Dictionary] = []
	target.set_meta("lidar_size", Vector3(.07, 1.0, .07))
	for distance in [1.0, 4.0, 8.0]:
		target.position = Vector3(0, .39, -distance)
		target.set_meta("lidar_reflectivity", 1.0)
		var geometric_rays := scan_hits(0, {})
		assert(geometric_rays > 0)
		for reflectivity in [.25, .7, 1.0]:
			target.set_meta("lidar_reflectivity", reflectivity)
			var detected := 0
			for seed_value in range(200):
				if scan_hits(seed_value, {"missing_probability": .02, "range_loss": .15}) > 0:
					detected += 1
			var per_ray: float = reflectivity * .98 * (1.0 - .15 * (distance - .035) / 12.0)
			var expected_detection := 1.0 - pow(1.0 - per_ray, geometric_rays)
			var target_rate := float(detected) / 200.0
			target_results.append({"range_m": distance, "reflectivity": reflectivity,
				"geometric_rays": geometric_rays, "detected_scans": detected,
				"trials": 200, "rate": target_rate, "expected": expected_detection})
			assert(absf(target_rate - expected_detection) < .1)
	arena.lidar_obstacles.clear()
	var false_returns := 0
	for seed_value in range(TRIALS):
		if sample(seed_value, {"spurious_probability": .02}) > 0:
			false_returns += 1
	assert(false_returns > 7 and false_returns < 40)
	var false_scans := 0
	var false_points := 0
	for seed_value in range(200):
		var count := scan_hits(seed_value, {"spurious_probability": .02})
		false_points += count
		if count > 0:
			false_scans += 1
	assert(false_points > 1000 and false_points < 2600 and false_scans > 190)
	# Measure actual delivery deadlines and scan periods on the quantized timeline.
	arena.lidar_parameters = {"measurement_hz": 4500.0, "rotation_variation": .08, "latency_s": .05}
	arena.lidar_rng.seed = 7
	arena.rolling_start = 0.0
	arena.rolling_period = .1
	arena.rolling_count = 450
	arena.rolling_sequence = 0
	arena.rolling_distances = PackedFloat32Array()
	arena.rolling_times.clear()
	arena.lidar_samples.clear()
	arena.pending_lidar.clear()
	var delivery_times: Array[float] = []
	for tick in range(1, 361):
		var time := float(tick) / 120.0
		var before: int = arena.lidar_samples.size()
		arena.acquire_physical_lidar(time)
		if arena.lidar_samples.size() > before:
			delivery_times.append(time)
	assert(delivery_times.size() >= 28)
	var period_sum := 0.0
	var min_delay := 1.0
	var max_delay := 0.0
	var min_count := 10000
	var max_count := 0
	for i in range(delivery_times.size()):
		var scan: Dictionary = arena.lidar_samples[i]
		var delay: float = delivery_times[i] - scan.end_time_s
		min_delay = minf(min_delay, delay)
		max_delay = maxf(max_delay, delay)
		min_count = mini(min_count, scan.distances_m.size())
		max_count = maxi(max_count, scan.distances_m.size())
		if i > 0:
			period_sum += scan.end_time_s - arena.lidar_samples[i - 1].end_time_s
	var mean_period := period_sum / (delivery_times.size() - 1)
	assert(mean_period > .09 and mean_period < .11 and min_delay >= .05 - .000001 and max_delay <= .05 + 1.0 / 120.0 + .000001 and min_count < max_count)
	var result := {"trials": TRIALS, "angular_noise_input_std_rad": .02,
		"angular_mean_rad": angular_mean, "angular_std_rad": angular_std,
		"angular_max_abs_rad": angular_max, "distance_mean_error_m": distance_mean, "distance_std_error_m": distance_std, "detection": results, "target_detection": target_results,
		"timing": {"scans": delivery_times.size(), "mean_period_s": mean_period, "min_delivery_delay_s": min_delay, "max_delivery_delay_s": max_delay, "min_points": min_count, "max_points": max_count}, "false_returns": false_returns, "false_scan_trials": 200, "false_scans": false_scans, "false_points": false_points, "spurious_probability": .02}
	var file := FileAccess.open("res://validation/results/lidar-statistics.json", FileAccess.WRITE)
	file.store_string(JSON.stringify(result, "  "))
	print("LiDAR statistics: mean angular error %.5f rad, std %.5f rad, false returns %d/%d" % [angular_mean, angular_std, false_returns, TRIALS])
	quit()

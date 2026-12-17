extends SceneTree

const Lidar = preload("res://lidar.gd")

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	for id in ["camera_central", "camera_lateral", "camera_robot"]:
		arena.sensor_scheduler.sensors[id].enabled = false
	for stone in arena.stones:
		stone.collision_layer = 0
	arena.other_robot.collision_layer = 0
	arena.robot.global_transform = Transform3D.IDENTITY
	var mast: Node3D = null
	for node in arena.lidar_obstacles:
		if node.get_parent() == arena.other_robot:
			mast = node
	assert(mast != null)
	var obstacles: Array[Node3D] = [mast]
	arena.lidar_obstacles = obstacles
	arena.match_started = true
	var before: int = arena.rolling_sequence
	while arena.rolling_sequence == before:
		await physics_frame
	arena.lidar_samples.clear()
	before = arena.rolling_sequence
	var robot_poses := {}
	var opponent_poses := {}
	while arena.rolling_sequence == before:
		await physics_frame
		var tick := roundi(arena.simulation_time * 120.0)
		robot_poses[tick] = arena.robot.global_transform
		opponent_poses[tick] = arena.other_robot.global_transform
	var scan: Dictionary = arena.lidar_samples.back()
	var first_tick := roundi(scan.start_time_s * 120.0)
	var last_tick := roundi(scan.end_time_s * 120.0)
	var travel: float = opponent_poses[first_tick].origin.distance_to(opponent_poses[last_tick].origin)
	var pose_at := func(t: float) -> Transform3D: return opponent_poses[roundi(t * 120.0)]
	var count := 0
	var max_error := 0.0
	for i in range(scan.distances_m.size()):
		var distance: float = scan.distances_m[i]
		if distance <= 0.0:
			continue
		var stamp: float = scan.start_time_s + scan.point_time_offsets_s[i]
		var tick := roundi(stamp * 120.0)
		var angle: float = TAU * float(i) / scan.distances_m.size()
		var expected: Dictionary = Lidar.trace(robot_poses[tick], obstacles, angle, Vector3(0, .39, 0), Vector3.ZERO, 12.0, stamp, arena.other_robot, pose_at)
		assert(expected.distance > 0.0)
		max_error = maxf(max_error, absf(distance - expected.distance))
		count += 1
	assert(count > 0 and travel > .001 and max_error < .0001)
	var file := FileAccess.open("res://validation/results/lidar-opponent-motion.json", FileAccess.WRITE)
	file.store_string(JSON.stringify({"opponent_displacement_m": travel, "hit_count": count, "max_pose_reconstruction_error_m": max_error}, "  "))
	print("Moving opponent: %d hits, displacement %.5f m, reconstructed error %.8f m" % [count, travel, max_error])
	quit()

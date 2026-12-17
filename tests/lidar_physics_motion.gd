extends SceneTree

const Lidar = preload("res://lidar.gd")
var arena
var wall: Node3D
var obstacles: Array[Node3D] = []

func _initialize() -> void:
	call_deferred("run")

func phase(command: Vector3) -> Dictionary:
	arena.remote_drive = Vector3.ZERO
	arena.robot.global_transform = Transform3D.IDENTITY
	# Synchronize to the end of a stationary revolution.
	var start_sequence: int = arena.rolling_sequence
	while arena.rolling_sequence == start_sequence:
		await physics_frame
	arena.lidar_samples.clear()
	arena.remote_drive = command
	arena.remote_deadline = 100.0
	start_sequence = arena.rolling_sequence
	var poses := {}
	while arena.rolling_sequence == start_sequence:
		await physics_frame
		poses[roundi(arena.simulation_time * 120.0)] = arena.robot.global_transform
	# The last step has now executed; physics_frame resumes before the next step.
	poses[roundi(arena.simulation_time * 120.0)] = arena.robot.global_transform
	var scan: Dictionary = arena.lidar_samples.back()
	var initial: Transform3D = poses[roundi(scan.start_time_s * 120.0)]
	var max_pose_error := 0.0
	var max_distortion := 0.0
	var compared := 0
	for i in range(scan.distances_m.size()):
		var observed: float = scan.distances_m[i]
		if observed <= 0:
			continue
		var stamp: float = scan.start_time_s + scan.point_time_offsets_s[i]
		var tick := roundi(stamp * 120.0)
		assert(poses.has(tick))
		var angle: float = TAU * float(i) / scan.distances_m.size()
		var actual: Dictionary = Lidar.trace(poses[tick], obstacles, angle, Vector3(0, .39, 0), Vector3.ZERO, 12.0)
		var snapshot: Dictionary = Lidar.trace(initial, obstacles, angle, Vector3(0, .39, 0), Vector3.ZERO, 12.0)
		if actual.distance > 0 and snapshot.distance > 0:
			max_pose_error = maxf(max_pose_error, absf(actual.distance - observed))
			max_distortion = maxf(max_distortion, absf(actual.distance - snapshot.distance))
			compared += 1
	assert(compared > 30)
	assert(max_pose_error < .0001)
	assert(max_distortion > .01)
	return {"compared_points": compared, "max_pose_reconstruction_error_m": max_pose_error,
		"max_distortion_m": max_distortion, "scan_start_s": scan.start_time_s,
		"scan_end_s": scan.end_time_s}

func run() -> void:
	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	for id in ["camera_central", "camera_lateral", "camera_robot"]:
		arena.sensor_scheduler.sensors[id].enabled = false
	for stone in arena.stones:
		stone.collision_layer = 0
	arena.other_robot.collision_layer = 0
	wall = Node3D.new()
	root.add_child(wall)
	wall.position = Vector3(0, .39, -1.0)
	wall.set_meta("lidar_size", Vector3(2, 1, .1))
	obstacles = [wall]
	arena.lidar_obstacles = obstacles
	arena.match_started = true
	var translation: Dictionary = await phase(Vector3(0, 1, 0))
	var rotation: Dictionary = await phase(Vector3(0, 0, 1))
	var file := FileAccess.open("res://validation/results/lidar-physics-motion.json", FileAccess.WRITE)
	file.store_string(JSON.stringify({"translation": translation, "rotation": rotation}, "  "))
	print("Controller motion: translation distortion %.4f m, rotation distortion %.4f m; actual poses reconstructed" % [translation.max_distortion_m, rotation.max_distortion_m])
	quit()

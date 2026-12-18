extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func determinant(m: Array) -> float:
	return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	var yellow: Dictionary = arena.sensor_calibrations(false)
	var blue: Dictionary = arena.sensor_calibrations(true)
	var p: Vector3 = arena.cameras[2].global_position
	var q: Vector3 = arena.other_lateral_camera.global_position
	assert(p.distance_to(Vector3(-q.x, q.y, -q.z)) < .00001)
	for cal in [yellow.lateral, yellow.robot, blue.lateral, blue.robot]:
		assert(absf(determinant(cal.parent_from_optical) - 1.0) < .0001)
		assert(float(cal.intrinsic_matrix[0][0]) > 0)
	assert(yellow.lateral.width == 640 and yellow.lateral.height == 360)
	assert(blue.lateral.width == 4624 and blue.lateral.height == 3472)
	assert(arena.other_stream.viewports[0].size == Vector2i(4624, 3472))
	assert(yellow.robot.parent_frame == "robot_base" and blue.robot.parent_frame == "robot_base")
	assert(yellow.lateral.parent_frame == "world" and blue.lateral.parent_frame == "world")
	for row in range(3):
		for column in range(4):
			assert(absf(yellow.robot.parent_from_optical[row][column] - blue.robot.parent_from_optical[row][column]) < .0001)
	assert(arena.stream.stream_camera_ids == ["lateral", "robot"])
	assert(arena.other_stream.stream_camera_ids == ["lateral", "robot"])
	assert(arena.other_sensor_scheduler.sensors.camera_lateral.frequency == 15)
	assert(arena.other_sensor_scheduler.sensors.camera_robot.frequency == 10)
	print("Two robot cameras and two mirrored lateral cameras have right-handed calibrations")
	arena.queue_free()
	quit()

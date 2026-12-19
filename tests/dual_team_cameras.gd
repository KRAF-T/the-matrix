extends SceneTree
## Per-team camera inventory and geometry in dual mode (central_camera_owner = "per_team").

func _initialize() -> void:
	call_deferred("run")

func mirror_y(m: Array) -> Array:
	# Camera on the mirror-image mount (plane x_godot = 0, i.e. standard-frame y -> -y). A real camera cannot be
	# reflected (its image would be flipped): position and viewing direction are mirrored, the image "right" axis
	# keeps pointing to the right of the mirrored view, so it is the mirrored axis with its sign reversed.
	var out := []
	for r in range(3):
		var flip := -1.0 if r == 1 else 1.0
		out.append([-flip * float(m[r][0]), flip * float(m[r][1]), flip * float(m[r][2]), flip * float(m[r][3])])
	return out

func rotate_z180(m: Array) -> Array:
	# Rotation of the world by 180 degrees about the vertical axis: diag(-1, -1, 1) * A
	var out := []
	for r in range(3):
		var row := []
		for c in range(4):
			row.append((-1.0 if r < 2 else 1.0) * float(m[r][c]))
		out.append(row)
	return out

func close(a: Array, b: Array) -> bool:
	for r in range(3):
		for c in range(4):
			if absf(float(a[r][c]) - float(b[r][c])) > 0.00001:
				return false
	return true

func determinant(m: Array) -> float:
	return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	assert(arena.central_camera_owner == "per_team")
	var yellow: Dictionary = arena.sensor_calibrations(false)
	var blue: Dictionary = arena.sensor_calibrations(true)
	# Same SDK identifiers for both teams, each with its own stream.
	assert(arena.enabled_support_ids().is_empty() and arena.enabled_support_ids(true).is_empty())   # candidate sites are off by default
	assert(arena.stream.stream_camera_ids == ["central", "lateral", "robot"])
	assert(arena.other_stream.stream_camera_ids == ["central", "lateral", "robot"])
	assert(arena.stream != arena.other_stream)
	assert(arena.stream.sources[0] == arena.cameras[1])
	assert(arena.other_stream.sources[0] == arena.cameras[4])
	assert(arena.other_stream.sources[1] == arena.other_lateral_camera and arena.other_stream.sources[2] == arena.other_camera)
	assert(arena.stream.shared_target == null)
	# Defaults: equivalent rate, resolution, field of view, effects profile.
	for id in ["central", "lateral", "robot"]:
		assert(arena.camera_settings_by_id[id].hz == arena.other_camera_settings[id].hz, id)
		assert(arena.camera_settings_by_id[id].resolution_px == arena.other_camera_settings[id].resolution_px, id)
		assert(is_equal_approx(float(arena.camera_settings_by_id[id].fov_deg), float(arena.other_camera_settings[id].fov_deg)), id)
		assert(yellow[id].width == blue[id].width and yellow[id].height == blue[id].height, id)
		assert(yellow[id].intrinsic_matrix == blue[id].intrinsic_matrix, id)
		assert(absf(determinant(yellow[id].parent_from_optical) - 1.0) < .0001 and absf(determinant(blue[id].parent_from_optical) - 1.0) < .0001, id)
	assert(arena.other_sensor_scheduler.sensors.camera_central.enabled and arena.other_sensor_scheduler.sensors.camera_central.frequency == arena.sensor_scheduler.sensors.camera_central.frequency)
	assert(is_equal_approx(arena.cameras[4].fov, arena.cameras[1].fov))
	# Calibration identifiers: distinct for distinct physical cameras.
	assert(yellow.central.calibration_id == "sim_central_640x360_v1")
	assert(blue.central.calibration_id == "sim_central_blue_640x360_v1")
	# Central masts: both cameras sit on the single mast at the table edge, so blue is the REFLECTION of yellow about x = 0.
	assert(yellow.central.parent_frame == "world" and blue.central.parent_frame == "world")
	assert(close(blue.central.parent_from_optical, mirror_y(yellow.central.parent_from_optical)))
	assert(not close(blue.central.parent_from_optical, rotate_z180(yellow.central.parent_from_optical)))
	# Lateral cameras: separate masts on opposite sides, related by a 180 degree ROTATION of the field (team frame).
	# Cameras are assigned by colour (general rules G.3/G.4): world +Y is the yellow side, so the yellow team's
	# mast cameras are on its own half and the blue team's on the other. parent_from_optical[1][3] is world y.
	assert(float(yellow.central.parent_from_optical[1][3]) > 0.0 and float(blue.central.parent_from_optical[1][3]) < 0.0)
	assert(float(yellow.lateral.parent_from_optical[1][3]) > 1.5 and float(blue.lateral.parent_from_optical[1][3]) < -1.5)
	assert(close(blue.lateral.parent_from_optical, rotate_z180(yellow.lateral.parent_from_optical)))
	assert(not close(blue.lateral.parent_from_optical, mirror_y(yellow.lateral.parent_from_optical)))
	# On-board cameras: identical in their own robot frames.
	assert(close(blue.robot.parent_from_optical, yellow.robot.parent_from_optical) and blue.robot.parent_frame == "robot_base")
	# The blue central camera is never served under its internal name in dual mode.
	assert(not arena.other_stream.stream_camera_ids.has("central_blue") and not arena.stream.stream_camera_ids.has("central_blue"))
	print("Per-team cameras: central/lateral/robot streamed to each team, mast mirrored, lateral rotated")
	arena.queue_free()
	quit()

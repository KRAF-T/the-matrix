extends SceneTree
## Optional beacon-support cameras (per_team): all candidate sites exist, only the enabled ones are streamed.

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	assert(arena.central_camera_owner == "per_team")
	# The three candidate sites of each team are enabled by this fixture and streamed after the three usual cameras.
	assert(arena.enabled_support_ids() == ["support_a", "support_b"] and arena.enabled_support_ids(true) == ["support_a", "support_b"])
	assert(arena.stream.stream_camera_ids == ["central", "lateral", "robot", "support_a", "support_b"])
	assert(arena.other_stream.stream_camera_ids == ["central", "lateral", "robot", "support_a", "support_b"])
	var yellow: Dictionary = arena.sensor_calibrations(false)
	var blue: Dictionary = arena.sensor_calibrations(true)
	for id in ["support_a", "support_b"]:
		var ty: float = yellow[id].parent_from_optical[1][3]
		var tb: float = blue[id].parent_from_optical[1][3]
		var xy: float = yellow[id].parent_from_optical[0][3]
		var xb: float = blue[id].parent_from_optical[0][3]
		assert(absf(ty) > 1.5 and absf(tb) > 1.5, "supports sit on an end edge: " + id)
		assert(absf(xy + xb) < 1e-6 and absf(ty + tb) < 1e-6, "blue is the yellow site rotated by 180 degrees: " + id)
		assert(yellow[id].width == 320 and yellow[id].height == 180 and yellow[id].parent_frame == "world")
	# Each end edge: two corner supports of one colour plus the centre support of the other (yellow end = +Y).
	var y_a: float = yellow.support_a.parent_from_optical[1][3]
	var y_b: float = yellow.support_b.parent_from_optical[1][3]
	var y_l: float = yellow.lateral.parent_from_optical[1][3]
	assert(y_a > 1.5 and y_l > 1.5 and y_b < -1.5, "yellow: two corners on its end, centre of the other end")
	assert(absf(float(yellow.support_a.parent_from_optical[0][3]) + 0.93) < 1e-6 and absf(float(yellow.lateral.parent_from_optical[0][3]) - 0.93) < 1e-6)
	assert(absf(float(yellow.support_b.parent_from_optical[0][3])) < 1e-6)
	var blue_ends := {"a": float(blue.support_a.parent_from_optical[1][3]), "b": float(blue.support_b.parent_from_optical[1][3]), "l": float(blue.lateral.parent_from_optical[1][3])}
	assert(blue_ends.a < -1.5 and blue_ends.l < -1.5 and blue_ends.b > 1.5, "blue mirrors it: its corners on the -Y end, its centre support on the yellow end")
	# Disabled by default: the standard fixture has no support in its inventory.
	assert(arena.other_sensor_scheduler.sensors.camera_support_b.enabled and arena.sensor_scheduler.sensors.camera_support_b.enabled)
	print("Support cameras: three sites per team on their own end edge, streamed when enabled")
	quit(0)

extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	assert(arena.camera_settings_by_id.central_blue.enabled and arena.camera_settings_by_id.central_blue.hz == 30)
	assert(arena.sensor_scheduler.sensors["camera_central_blue"].enabled)
	assert(arena.stream.stream_camera_ids == ["central", "lateral", "robot", "central_blue"])
	var calibrations: Dictionary = arena.sensor_calibrations()
	var yellow: Array = calibrations.central.parent_from_optical
	var blue: Array = calibrations.central_blue.parent_from_optical
	assert(calibrations.central_blue.parent_frame == "world")
	assert(calibrations.central_blue.calibration_id.begins_with("sim_central_blue_640x360"))
	# Les deux caméras sont symétriques par rapport au plan x = 0 de la table (axe y de la convention standard).
	assert(is_equal_approx(float(yellow[1][3]), -float(blue[1][3])) and is_equal_approx(float(yellow[0][3]), float(blue[0][3])) and is_equal_approx(float(yellow[2][3]), float(blue[2][3])))
	print("Central blue camera is configured, scheduled, streamed and calibrated.")
	quit()

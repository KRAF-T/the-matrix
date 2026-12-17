extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.camera_settings_by_id["central"]["resolution_px"] = [1920, 1440]
	arena.camera_settings_by_id["robot"]["resolution_px"] = [4624, 3472]
	arena.cameras[3].fov = 60.0
	var calibrations: Dictionary = arena.sensor_calibrations()
	assert(calibrations.central.width == 1920 and calibrations.central.height == 1440)
	assert(calibrations.robot.width == 4624 and calibrations.robot.height == 3472)
	assert(absf(calibrations.robot.intrinsic_matrix[1][1] - 1736.0 / tan(deg_to_rad(30.0))) < 0.01)
	var stream = preload("res://camera_stream.gd").new()
	root.add_child(stream)
	stream.stream_camera_ids = ["robot"]
	stream.camera_settings = arena.camera_settings_by_id
	stream.add_capture_viewport(arena.get_world_3d(), arena.cameras[3], 0)
	assert(stream.viewports[0].size == Vector2i(4624, 3472))
	assert(stream.capture_cameras[0].fov == 60.0)
	print("Independent camera dimensions, FOV and calibration verified.")
	quit()

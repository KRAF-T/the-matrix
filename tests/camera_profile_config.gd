extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	var central: Dictionary = arena.camera_settings_by_id.central
	var robot: Dictionary = arena.camera_settings_by_id.robot

	assert(Vector2i(int(central.resolution_px[0]), int(central.resolution_px[1])) == Vector2i(640, 480) and central.hz == 30)
	assert(Vector2i(int(robot.resolution_px[0]), int(robot.resolution_px[1])) == Vector2i(4624, 3472) and robot.hz == 10)
	assert(int(arena.camera_settings_by_id.lateral.resolution_px[0]) == 640 and int(arena.camera_settings_by_id.lateral.resolution_px[1]) == 360)
	assert(arena.sensor_calibrations().robot.width == 4624)
	assert(not arena.camera_settings_by_id.central_blue.enabled and not arena.sensor_scheduler.sensors["camera_central_blue"].enabled)
	print("Profile merge, explicit mast mapping and per-camera isolation verified.")
	quit()

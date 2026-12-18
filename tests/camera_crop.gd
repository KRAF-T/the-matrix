extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	var cal: Dictionary = arena.sensor_calibrations().central
	var focal := 480.0 / tan(deg_to_rad(76.0) / 2.0)
	if cal.width != 640 or cal.height != 480 or absf(cal.intrinsic_matrix[0][0] - focal) > 0.001 or absf(cal.intrinsic_matrix[0][2] - 320.0) > 0.001 or absf(cal.intrinsic_matrix[1][2] - 360.0) > 0.001 or not cal.calibration_id.contains("_c"):
		push_error("Crop calibration is inconsistent")
		quit(1)
		return
	if arena.stream.viewports[0].size != Vector2i(1280, 960) or arena.stream.physical_outputs[0].size != Vector2i(640, 480):
		push_error("Crop render/output dimensions are inconsistent")
		quit(1)
		return
	print("Crop projection, calibration and render sizes verified.")
	quit()

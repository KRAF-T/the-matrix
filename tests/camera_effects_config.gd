extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	var calibration: Dictionary = arena.sensor_calibrations().central
	assert(calibration.distortion_model == "brown_conrady")
	assert(calibration.distortion_coefficients.size() == 5)
	assert(absf(calibration.distortion_coefficients[0] - 0.1) < 0.00001)
	assert(calibration.calibration_id.contains("_d"))
	assert(arena.stream.physical_outputs[0] != null)
	assert(arena.stream.physical_outputs[1] == null)
	print("Optical effects configuration and calibration identity verified.")
	quit()

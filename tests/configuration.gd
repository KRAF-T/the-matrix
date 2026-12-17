extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	if arena.camera_resolution != Vector2i(320, 240) or arena.wheel_order != ["rear_right", "front_left", "front_right", "rear_left"]:
		push_error("Camera resolution or wheel ordering not applied")
		quit(1)
		return
	if arena.chassis_dimensions.distance_to(Vector3(.27, .20, .29)) > .0001 or absf(arena.gripper.jaw_open - .17) > .0001:
		push_error("Chassis or gripper configuration not applied")
		quit(1)
		return
	var shape: BoxShape3D = arena.robot.get_child(0).shape
	if shape.size.distance_to(arena.chassis_dimensions) > .0001:
		push_error("Configured chassis collision dimensions not applied")
		quit(1)
		return
	var cal: Dictionary = arena.sensor_calibrations().robot
	if cal.width != 320 or cal.height != 240 or absf(cal.intrinsic_matrix[1][1] - 120.0 / tan(deg_to_rad(66.0) / 2.0)) > .001:
		push_error("Configured camera calibration is inconsistent")
		quit(1)
		return
	print("Non-default chassis, gripper, encoder order and camera calibration verified.")
	quit()

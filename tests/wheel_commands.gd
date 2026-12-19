extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	if not arena.dual_robot or arena.other_gripper == null:
		push_error("Dual robot initialization failed")
		quit(1)
		return
	arena.match_started = true
	# Right-side wheels only: the robot must turn (yaw changes), not just translate.
	var yaw0: float = arena.other_robot.rotation.y
	arena.other_wheels = PackedFloat32Array([0, 0, 1, 1])
	arena.other_deadline = arena.simulation_time + 0.5
	for i in range(30):
		await physics_frame
	if absf(arena.other_robot.rotation.y - yaw0) < 0.05:
		push_error("Independent wheel command did not rotate the robot")
		quit(1)
		return
	for i in range(60):
		await physics_frame
	var settled: float = arena.other_robot.rotation.y
	for i in range(10):
		await physics_frame
	if absf(arena.other_robot.rotation.y - settled) > 0.002:
		push_error("Wheel command watchdog failed")
		quit(1)
		return
	print("Wheel command rotated %.3f rad; watchdog stopped it" % (settled - yaw0))
	quit(0)

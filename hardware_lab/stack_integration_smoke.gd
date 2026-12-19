extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	await process_frame
	assert(arena.gripper != null)
	assert(arena.gripper.get_script().resource_path == "res://hardware_lab/stack_gripper.gd")
	arena.gripper.lift_stack()
	assert(absf(arena.gripper.target_height - 0.065) < 0.00001)
	print("PASS experimental stack gripper selected and 10 mm stroke commanded")
	quit()

extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	await process_frame
	assert(arena.gripper != null)
	assert(arena.gripper.get_script().resource_path == "res://hardware_lab/guided_gripper.gd")
	assert(arena.gripper.rails.size() == 2)
	print("PASS experimental guided gripper selected with two collision rails")
	quit()

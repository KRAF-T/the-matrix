extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	var stone: RigidBody3D = arena.stones[0]
	stone.freeze = true
	stone.global_position = Vector3(0.17, 0.055, -0.22)
	PhysicsServer3D.body_set_state(stone.get_rid(), PhysicsServer3D.BODY_STATE_TRANSFORM, stone.global_transform)
	arena.robot.global_position = Vector3.ZERO
	arena.robot.rotation.y = 0
	await physics_frame
	var blocked: bool = not arena.gripper.geometry_clear(0.055, 0.163)
	var clear: bool = arena.gripper.geometry_clear(0.275, 0.163)
	print("Mors contre obstacle : ", blocked, "; à hauteur libre : ", clear)
	if not blocked or not clear:
		quit(1)
		return
	quit(0)

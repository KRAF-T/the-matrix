extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var hz := 120
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--hz="):
			hz = int(arg.trim_prefix("--hz="))
	Engine.physics_ticks_per_second = hz
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	arena.sensor_mode = true
	arena.other_robot.collision_layer = 0
	arena.other_robot.collision_mask = 0
	for stone in arena.stones:
		stone.collision_layer = 0
		stone.collision_mask = 0
	arena.robot.global_position = Vector3.ZERO
	arena.robot.rotation.y = 0.0
	var wall := StaticBody3D.new()
	var collider := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = Vector3(3.0, 0.3, 0.04)
	collider.shape = box
	wall.add_child(collider)
	wall.position = Vector3(0, .15, -.45)
	arena.add_child(wall)
	for i in range(10):
		await physics_frame
	var model = preload("res://drivetrain.gd").new()
	model.configure({})
	for i in range(hz * 2):
		arena.move_robot_body(arena.robot, arena.gripper, model, Vector3(.15, .20, 0), 1.0 / float(hz))
		await physics_frame
	var p: Vector3 = arena.robot.global_position
	print("wall slide position: ", p)
	if p.x < .20 or p.z < -.18:
		push_error("Robot cannot slide along a fixed wall without penetrating it")
		quit(1)
		return
	arena.queue_free()
	quit()

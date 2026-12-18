extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	for index in range(1, arena.stones.size()):
		arena.stones[index].queue_free()
	arena.stones[0].global_position = Vector3(0, .055, -.85)
	arena.robot.global_position = Vector3(-.6, 0, .65)
	arena.robot.rotation.y = -PI / 2
	arena.other_robot.global_position = Vector3(.6, 0, .65)
	arena.other_robot.rotation.y = PI / 2
	arena.match_started = true
	arena.remote_drive = Vector3(0, 1, 0)
	arena.other_drive = Vector3(0, 1, 0)
	arena.remote_deadline = 10
	arena.other_deadline = 10
	for i in range(240):
		await physics_frame
	var gap: float = arena.other_robot.global_position.x - arena.robot.global_position.x
	if gap < .27 or gap > .70:
		push_error("Dual robot collision gap invalid: %f" % gap)
		quit(1)
		return
	arena.remote_drive = Vector3.ZERO
	arena.other_drive = Vector3.ZERO
	arena.robot.global_position = Vector3(-1.0, 0, -.65)
	arena.other_robot.global_position = Vector3(-.6, 0, .65)
	arena.other_robot.rotation.y = -PI / 2
	var target: RigidBody3D = arena.stones[0]
	target.freeze = true
	target.global_position = Vector3(0, .055, .65)
	target.linear_velocity = Vector3.ZERO
	target.angular_velocity = Vector3.ZERO
	await physics_frame
	target.freeze = false
	var start: Vector3 = target.global_position
	arena.other_drive = Vector3(0, 1, 0)
	for i in range(240):
		await physics_frame
	print("Push test robot ", arena.other_robot.global_position, " stone ", target.global_position, " initial ", start)
	if target.global_position.x - start.x < .02:
		push_error("Blue robot did not push the stone")
		quit(1)
		return
	print("Dual robot collision gap %.3f m; blue pushed stone %.3f m" % [gap, target.global_position.x - start.x])
	arena.queue_free()
	quit()

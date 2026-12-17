extends SceneTree
var arena
func _initialize() -> void:
	call_deferred("run")
func run() -> void:
	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	var stone: RigidBody3D = arena.stones[0]
	stone.global_position = Vector3(0.5, 0.06, -0.65)
	stone.linear_velocity = Vector3.ZERO
	arena.other_robot.global_position = Vector3(0.1, 0, -0.65)
	arena.other_robot.rotation.y = 0
	var old_stone := stone.global_position
	var max_step := 0.0
	for tick in range(240):
		var previous: Vector3 = arena.other_robot.global_position
		arena.update_other_robot(0.0)
		await physics_frame
		max_step = maxf(max_step, arena.other_robot.global_position.distance_to(previous))
	print("Adversaire: pierre déplacée %.3f m, pas max %.4f m, hauteur %.4f m" % [stone.global_position.distance_to(old_stone), max_step, arena.other_robot.global_position.y])
	if stone.global_position.distance_to(old_stone) < 0.04 or max_step > 0.012 or absf(arena.other_robot.global_position.y) > 0.001:
		quit(1)
		return
	arena.robot.global_position = Vector3(0.65, 0, -0.65)
	arena.robot.rotation.y = 0
	arena.other_robot.global_position = Vector3(0.1, 0, -0.65)
	for tick in range(160):
		arena.update_other_robot(0.0)
		await physics_frame
	var gap: float = arena.robot.global_position.x - arena.other_robot.global_position.x
	print("Collision entre robots : écart X %.3f m" % gap)
	if gap < 0.26:
		quit(1)
		return
	quit(0)

extends SceneTree
var arena
var failures := 0

func _initialize() -> void:
	call_deferred("run")

func wait_steps(count: int) -> void:
	for i in range(count):
		await physics_frame

func press(code: Key, pressed: bool) -> void:
	var event := InputEventKey.new()
	event.physical_keycode = code
	event.pressed = pressed
	Input.parse_input_event(event)

func check(condition: bool, message: String) -> void:
	if not condition:
		failures += 1
		push_error(message)

func run() -> void:
	for index in [5, 4, 3]:
		arena = load("res://main.tscn").instantiate()
		root.add_child(arena)
		arena.other_robot.collision_layer = 0
		arena.other_robot.collision_mask = 0
		# Remove the boxes above the desired level, leaving its lower supports.
		for higher in range(index + 1, 6):
			arena.stones[higher].queue_free()
		await wait_steps(120)
		var grip = arena.gripper
		var stone: RigidBody3D = arena.stones[index]
		var start := stone.global_position
		arena.robot.global_position = Vector3(start.x, 0, start.z + 0.250)
		arena.robot.rotation.y = 0
		grip.open()
		grip.set_level(index - 3)
		await wait_steps(160)
		grip.close()
		await wait_steps(15)
		check(grip.held == stone, "Échec de la prise au niveau %d: %s" % [index - 2, grip.status])
		if grip.held == stone:
			var grasp_y := stone.global_position.y
			grip.lift_clearance()
			await wait_steps(150)
			check(stone.global_position.y > grasp_y + (0.2825 - grip.LEVELS[index-3]) * 0.6 - 0.004,
				"Levage insuffisant au niveau %d : %s" % [index - 2, grip.status])
			var before_move: Vector3 = arena.robot.global_position
			var initial_relative: Vector3 = arena.robot.to_local(stone.global_position)
			press(KEY_S, true)
			await wait_steps(100)
			press(KEY_S, false)
			check(arena.robot.global_position.distance_to(before_move) > 0.12, "Le robot ne peut pas retirer la pierre.")
			check(arena.robot.to_local(stone.global_position).distance_to(initial_relative) < 0.02, "La pierre ne suit pas la pince.")
			print("Niveau ", index - 2, " : prise, levage, recul et dépose")
			grip.open()
			await wait_steps(90)
			check(grip.held == null and not stone.freeze, "La pierre reste attachée après ouverture.")
			check(absf(stone.global_position.y - 0.055) < 0.025, "La pierre n'est pas retombée sur la table.")
		arena.queue_free()
		await process_frame
	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.other_robot.collision_layer = 0
	arena.other_robot.collision_mask = 0
	await wait_steps(120)
	var low: RigidBody3D = arena.stones[3]
	arena.robot.global_position = Vector3(low.global_position.x, 0, low.global_position.z + 0.250)
	arena.robot.rotation.y = 0
	arena.gripper.close()
	await wait_steps(15)
	check(arena.gripper.held == low, "Impossible de saisir la pierre basse pour vérifier le blocage.")
	arena.gripper.lift_clearance()
	await wait_steps(60)
	check(arena.gripper.status == "levage bloqué", "Le levage doit être bloqué par les pierres au-dessus.")
	print("Levage sous une pile : ", arena.gripper.status)
	quit(1 if failures else 0)

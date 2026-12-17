extends SceneTree

var arena: Node
var failures := 0

func _initialize() -> void:
	call_deferred("run")

func frames(count: int) -> void:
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
	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	await frames(120)
	var stone: RigidBody3D = arena.stones[0]
	var stone_start := stone.global_position
	check(absf(stone_start.y - 0.055) < 0.01, "La pile ne repose pas sur la table.")
	arena.robot.global_position = stone_start + Vector3(0, -stone_start.y, 0.38)
	arena.robot.rotation.y = 0.0
	press(KEY_UP, true)
	var robot_before: Vector3 = arena.robot.global_position
	var previous_robot := robot_before
	var previous_stones: Array[Vector3] = []
	for item in arena.stones:
		previous_stones.append(item.global_position)
	var max_robot_step := 0.0
	var max_stone_step := 0.0
	var max_robot_height := 0.0
	for tick in range(240):
		await physics_frame
		var robot_pos: Vector3 = arena.robot.global_position
		max_robot_step = maxf(max_robot_step, robot_pos.distance_to(previous_robot))
		max_robot_height = maxf(max_robot_height, absf(robot_pos.y))
		previous_robot = robot_pos
		for i in range(arena.stones.size()):
			var stone_pos: Vector3 = arena.stones[i].global_position
			max_stone_step = maxf(max_stone_step, stone_pos.distance_to(previous_stones[i]))
			previous_stones[i] = stone_pos
	press(KEY_UP, false)
	check(stone.global_position.distance_to(stone_start) > 0.02, "La pierre n'a pas été poussée.")
	check(arena.robot.global_position.distance_to(robot_before) > 0.03, "Le robot n'a pas avancé.")
	check(max_robot_step < 0.012, "Saut du robot au contact.")
	check(max_robot_height < 0.001, "Le robot s'est soulevé.")
	check(max_stone_step < 0.08, "Déplacement brusque d'une pierre.")
	print("Pile: pas robot max %.4f m, hauteur max %.4f m, pas pierre max %.4f m" % [max_robot_step, max_robot_height, max_stone_step])

	arena.robot.global_position = Vector3(1.1, 0, 0)
	arena.robot.rotation.y = -PI / 2.0
	press(KEY_UP, true)
	await frames(120)
	press(KEY_UP, false)
	check(arena.robot.global_position.x <= 1.362, "Le robot a traversé la bordure.")
	check(absf(arena.robot.global_position.y) < 0.001, "Le robot a sauté sur la bordure.")
	print("Bordure: x = %.4f m" % arena.robot.global_position.x)

	arena.robot.global_position = Vector3(1.35, 0, 0)
	press(KEY_LEFT, true)
	await frames(120)
	press(KEY_LEFT, false)
	check(absf(arena.robot.global_position.y) < 0.001, "Le robot a sauté pendant une rotation.")
	check(arena.robot.global_position.x <= 1.362, "Le robot a traversé la bordure en tournant.")
	print("Rotation près de la bordure: x = %.4f m" % arena.robot.global_position.x)
	quit(1 if failures else 0)

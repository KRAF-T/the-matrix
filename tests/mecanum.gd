extends SceneTree

const Mecanum = preload("res://mecanum.gd")
const RADIUS := 0.042
const LEVER := 0.2135
const MAX_SPEED := 0.35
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
	for command in [Vector3(0, 0.2, 0), Vector3(0.2, 0, 0), Vector3(0, 0, 0.5), Vector3(0.1, 0.1, 0.2)]:
		var wheels := Mecanum.wheel_speeds(command.y, command.x, command.z, RADIUS, LEVER, MAX_SPEED)
		var actual := Mecanum.body_velocity(wheels, RADIUS, LEVER)
		check(actual.distance_to(command) < 0.00001, "Cinématique inverse/directe incohérente.")
		for wheel in wheels:
			check(absf(wheel * RADIUS) <= MAX_SPEED + 0.00001, "Vitesse de roue hors limite.")
	var limited := Mecanum.wheel_speeds(0.35, 0.35, 1.6, RADIUS, LEVER, MAX_SPEED)
	for wheel in limited:
		check(absf(wheel * RADIUS) <= MAX_SPEED + 0.00001, "Saturation des roues incorrecte.")

	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	await frames(120)
	arena.robot.global_position = Vector3(0, 0, 0)
	arena.robot.rotation.y = 0.0
	press(KEY_D, true)
	await frames(60)
	press(KEY_D, false)
	var position: Vector3 = arena.robot.global_position
	check(position.x > 0.30 and absf(position.z) < 0.01, "Translation à droite incorrecte.")
	check(absf(arena.robot.rotation.y) < 0.001, "La translation fait tourner le robot.")
	print("Translation latérale après 1 s : ", position)

	arena.robot.global_position = Vector3(1.1, 0, 0)
	press(KEY_D, true)
	await frames(90)
	press(KEY_D, false)
	check(arena.robot.global_position.x <= 1.362, "Translation latérale à travers la bordure.")
	check(absf(arena.robot.global_position.y) < 0.001, "Robot soulevé contre la bordure.")
	print("Translation contre la bordure : ", arena.robot.global_position)

	arena.robot.global_position = Vector3(0, 0, 0)
	arena.robot.rotation.y = 0.0
	press(KEY_LEFT, true)
	await frames(30)
	press(KEY_LEFT, false)
	check(arena.robot.rotation.y > 0.2, "Rotation gauche incorrecte.")
	check(arena.robot.global_position.length() < 0.01, "La rotation déplace le robot.")
	print("Rotation sur place : %.3f rad" % arena.robot.rotation.y)

	var stone: RigidBody3D = arena.stones[0]
	var stone_start := stone.global_position
	arena.robot.global_position = Vector3(stone_start.x - 0.30, 0, stone_start.z)
	arena.robot.rotation.y = 0.0
	press(KEY_D, true)
	var peak_step := 0.0
	var last: Vector3 = arena.robot.global_position
	for tick in range(180):
		await physics_frame
		peak_step = maxf(peak_step, arena.robot.global_position.distance_to(last))
		last = arena.robot.global_position
	press(KEY_D, false)
	check(stone.global_position.distance_to(stone_start) > 0.02, "La translation latérale ne pousse pas la pierre.")
	check(peak_step < 0.012, "Saut pendant la poussée latérale.")
	check(absf(arena.robot.global_position.y) < 0.001, "Robot soulevé pendant la poussée latérale.")
	print("Poussée latérale : pierre %.3f m, pas robot max %.4f m" % [
		stone.global_position.distance_to(stone_start), peak_step])

	# Isolated push (AUDIT-MECANUM-001): in the sequence above the first stone hit can be a neighbour of the
	# measured one, which had already moved. Here only the target remains, at rest and in place, the opponent
	# does not collide, and the push must move the target in the commanded direction without sinking it.
	arena.other_robot.collision_layer = 0
	arena.other_robot.collision_mask = 0
	var target: RigidBody3D = arena.stones[0]
	for other in arena.stones:
		if other != target:
			other.freeze = true
			other.collision_layer = 0
			other.collision_mask = 0
			other.global_position = Vector3(0, -5, 0)
	target.linear_velocity = Vector3.ZERO
	target.angular_velocity = Vector3.ZERO
	target.global_transform = Transform3D(Basis.IDENTITY, Vector3(0.40, stone_start.y, 0.40))
	arena.robot.global_position = Vector3(0.10, 0, 0.40)
	arena.robot.rotation.y = 0.0
	await frames(30)
	var target_start := target.global_position
	var lowest := target_start.y
	press(KEY_D, true)
	for tick in range(180):
		await physics_frame
		lowest = minf(lowest, target.global_position.y)
	press(KEY_D, false)
	var moved := target.global_position - target_start
	check(moved.x > 0.02, "Poussée isolée : la pierre cible ne s'est pas déplacée vers +x (%.3f m)." % moved.x)
	check(absf(moved.z) < 0.5 * absf(moved.x), "Poussée isolée : déplacement hors de l'axe de poussée.")
	check(lowest > target_start.y - 0.005, "Poussée isolée : la pierre s'enfonce dans le plateau (%.4f m)." % lowest)
	print("Poussée isolée : pierre %.3f m vers +x, hauteur min %.4f m" % [moved.x, lowest])
	quit(1 if failures else 0)

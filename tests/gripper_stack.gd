extends SceneTree
# Stack carrying (gripper option carry_stack): grip the bottom stone of a three-stone stack, raise it, move it with
# a moderate acceleration (the stack follows), put it down (a wall of three remains), then check that an abrupt
# start sheds the upper stones.
# godot --headless --path . --script res://tests/gripper_stack.gd -- --physics
var arena
var failures := 0

func _initialize() -> void:
	call_deferred("run")

func wait_steps(count: int) -> void:
	for i in range(count):
		await physics_frame

func check(condition: bool, message: String) -> void:
	if not condition:
		failures += 1
		push_error(message)

# Moves the robot along its own +z (backwards) with a trapezoidal profile.  The arena's own physics step is paused
# meanwhile and the gripper advanced here, right after each robot step, as the arena does (moving the robot from
# the test coroutine instead would interleave unevenly with the arena's step and fake velocity jumps).
func slide_back(distance: float, speed: float, accel: float) -> void:
	var dt := 1.0 / Engine.physics_ticks_per_second
	var peak := minf(speed, sqrt(accel * distance))
	var ramp := peak / accel
	var total := 2.0 * ramp + (distance - peak * ramp) / peak
	arena.set_physics_process(false)
	var t := 0.0
	while t < total:
		t += dt
		var v := minf(peak, minf(accel * t, accel * maxf(total - t, 0.0)))
		arena.robot.global_position += arena.robot.global_basis.z * v * dt
		arena.gripper.advance(dt)
		await physics_frame
	arena.set_physics_process(true)

func grip_stack() -> Array:
	var bottom: RigidBody3D = arena.stones[3]
	arena.robot.global_position = Vector3(bottom.global_position.x, 0, bottom.global_position.z + 0.250)
	arena.robot.rotation.y = 0
	var grip = arena.gripper
	grip.carry_stack = true
	grip.open()
	grip.set_level(0)
	await wait_steps(60)
	grip.close()
	await wait_steps(15)
	return [grip, bottom]

func new_arena() -> void:
	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.other_robot.collision_layer = 0
	arena.other_robot.collision_mask = 0
	await wait_steps(120)

func run() -> void:
	await new_arena()
	var result: Array = await grip_stack()
	var grip = result[0]
	var bottom: RigidBody3D = result[1]
	check(grip.held == bottom, "Prise de la pierre du bas impossible : %s" % grip.status)
	check(grip.riders.size() == 2, "La pile devrait porter 2 pierres, %d trouvées." % grip.riders.size())
	var uppers: Array = grip.riders.duplicate()
	grip.lift_clearance()
	await wait_steps(40)
	check(absf(grip.height - (grip.LEVELS[0] + grip.stack_lift)) < 0.001, "Hauteur de levée de la pile incorrecte : %.4f" % grip.height)
	check(grip.status != "levage bloqué", "Levée de la pile bloquée.")
	var relative: Array = []
	for s in [bottom] + uppers:
		relative.append(arena.robot.to_local(s.global_position))
	await slide_back(0.30, 0.6, 1.5)
	await wait_steps(5)
	check(grip.riders.size() == 2, "La pile a glissé à 1,5 m/s² : %s" % grip.status)
	var i := 0
	for s in [bottom] + uppers:
		check(arena.robot.to_local(s.global_position).distance_to(relative[i]) < 0.01, "La pierre %d ne suit pas la pince." % i)
		i += 1
	grip.set_level(0)
	await wait_steps(40)
	grip.open()
	await wait_steps(120)
	check(grip.held == null and grip.riders.is_empty(), "La pile reste attachée après ouverture.")
	var levels := []
	for s in [bottom] + uppers:
		levels.append(snappedf(s.global_position.y, 0.01))
		check(not s.freeze, "Une pierre reste figée après ouverture.")
		check(absf(s.global_basis.y.dot(Vector3.UP)) > 0.99, "Une pierre s'est renversée à la dépose.")
	check(levels == [0.05, 0.16, 0.27] or levels == [0.06, 0.16, 0.27] or levels == [0.05, 0.17, 0.28] or levels == [0.06, 0.17, 0.28],
		"La pile déposée n'est pas un mur de trois niveaux : %s" % [levels])
	print("Pile entière : prise par le bas, levée, déplacement à 1,5 m/s² et dépose ", levels)
	arena.queue_free()
	await process_frame

	await new_arena()
	result = await grip_stack()
	grip = result[0]
	uppers = grip.riders.duplicate()
	check(uppers.size() == 2, "La pile devrait porter 2 pierres.")
	grip.lift_clearance()
	await wait_steps(40)
	# Abrupt start: 0 to 0.6 m/s in one step, far above mu * g.
	await slide_back(0.15, 0.6, 1000.0)
	await wait_steps(5)
	# (the status may already show the stones falling against the gripped one, so check the state itself)
	check(grip.riders.is_empty(), "Un départ brutal devrait faire glisser la pile : %s" % grip.status)
	for s in uppers:
		check(not s.freeze, "Une pierre du dessus reste attachée après le glissement.")
	check(grip.held == result[1], "La pierre du bas doit rester dans la pince.")
	print("Départ brutal : pierres du dessus libérées (", grip.status, ")")
	quit(1 if failures else 0)

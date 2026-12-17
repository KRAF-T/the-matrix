extends SceneTree

var arena

func _initialize() -> void:
	call_deferred("run")

func frames(count: int) -> void:
	for i in range(count):
		await physics_frame

func run() -> void:
	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.match_mode = true
	arena.match_started = true
	arena.robot.global_position = Vector3(0, 0, 0)
	arena.robot.rotation.y = 0
	arena.remote_drive = Vector3(1, 0, 0)
	arena.remote_deadline = Time.get_ticks_msec() / 1000.0 + 1.0
	await frames(24)
	var driven: Vector3 = arena.robot.global_position
	if driven.x < 0.08:
		push_error("La commande à distance n'a pas déplacé le robot.")
		quit(1)
		return
	arena.remote_deadline = 0.0
	await frames(10)
	var stopped: Vector3 = arena.robot.global_position
	await frames(20)
	if arena.robot.global_position.distance_to(stopped) > 0.001:
		push_error("Le robot ne s'arrête pas après expiration.")
		quit(1)
		return
	arena.simulation_time = 99.99
	arena.gripper.set_level(2)
	await frames(5)
	if not arena.match_ended or arena.simulation_time != 100.0:
		push_error("Le match ne s'arrête pas à 100 secondes.")
		quit(1)
		return
	var height: float = arena.gripper.height
	await frames(10)
	if arena.gripper.height != height:
		push_error("La pince continue après la fin du match.")
		quit(1)
		return
	print("Commande distante : déplacement %.3f m, expiration et arrêt des actionneurs à 100 s vérifiés." % driven.x)
	quit(0)

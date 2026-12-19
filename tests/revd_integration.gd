extends SceneTree
## Arène complète avec examples/configs/revd.json : le profil "revd" choisit le modèle d'efforts,
## la base avance, et un obstacle arrête le robot sans que le modèle garde sa vitesse.

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	assert(arena.drivetrain.has_method("observe_body_velocity"), "profil revd non appliqué")
	assert(absf(arena.wheel_radius - 0.030) < 0.000001)
	for stone in arena.stones:
		stone.collision_layer = 0
	arena.other_robot.collision_layer = 0
	arena.robot.global_position = Vector3.ZERO
	arena.robot.rotation = Vector3.ZERO
	arena.match_started = true
	arena.remote_drive = Vector3(0, 1, 0)
	arena.remote_deadline = 1000.0
	for i in range(120):
		await physics_frame
	var truth: Dictionary = arena.evaluation_state()
	var travelled: float = -arena.robot.global_position.z
	assert(travelled > 0.25 and travelled < 0.36, "distance %f" % travelled)
	assert(absf(arena.drivetrain.effective.y - 0.35) < 0.01)
	assert(absf(truth.actual_wheel_rad_s[0]) > 10.0)
	# Jusqu'au premier obstacle : le robot reste arrêté, les roues patinent contre l'adhérence des galets.
	for i in range(480):
		await physics_frame
	var z_before: float = arena.robot.global_position.z
	for i in range(120):
		await physics_frame
	var z: float = arena.robot.global_position.z
	assert(z < -0.6 and z > -0.86, "z %f" % z)
	assert(absf(z - z_before) < 0.003, "le robot bouge encore : %f" % (z - z_before))
	assert(absf(arena.drivetrain.slip[0]) > 0.1)
	print("Rev D integration: profile, travel %.3f m in 1 s, obstacle stop at z %.3f m with wheel slip" % [travelled, z])
	quit()

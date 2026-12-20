extends SceneTree
## Mode deux robots avec examples/configs/revd.json : les deux robots ont la même boîte de
## collision, celle de chassis_dimensions_godot_m, au même centrage (audit de la PR #14).

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	assert(arena.dual_robot, "lancer avec --dual-robot")
	assert(arena.chassis_dimensions.is_equal_approx(Vector3(0.30, 0.22, 0.30)))
	var yellow := arena.robot.get_child(0) as CollisionShape3D
	var blue := arena.other_robot.get_child(0) as CollisionShape3D
	assert(yellow.shape.size.is_equal_approx(arena.chassis_dimensions), "jaune %s" % yellow.shape.size)
	assert(blue.shape.size.is_equal_approx(arena.chassis_dimensions), "bleu %s" % blue.shape.size)
	assert(yellow.position.is_equal_approx(blue.position))
	assert(arena.other_drivetrain.has_method("observe_body_velocity"), "profil revd non appliqué au bleu")
	print("Rev D dual geometry: both robots use %s and the revd drivetrain" % arena.chassis_dimensions)
	quit()

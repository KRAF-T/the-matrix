extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	var effects: Dictionary = arena.camera_settings_by_id.central.effects
	if not effects.enabled or absf(effects.exposure_gain - 0.5) > 0.00001 or absf(effects.noise_std - 0.035) > 0.00001 or arena.stream.physical_outputs[0] == null or arena.stream.physical_outputs[1] != null:
		push_error("Camera effects profile merge or isolation failed")
		quit(1)
		return
	print("Camera degradation profile, override and isolation verified.")
	quit()

extends SceneTree

func _initialize() -> void:
	var m = load("res://mecanum.gd")
	var motor = load("res://drivetrain.gd").new()
	var profiles: Dictionary = JSON.parse_string(FileAccess.get_file_as_string("res://dynamics_profiles.json"))
	var wheels: PackedFloat32Array = m.wheel_speeds(0.3, 0.1, 0.2, 0.042, 0.2135, 0.35)
	var iterations := 100000
	var start := Time.get_ticks_usec()
	for i in range(iterations):
		m.body_velocity(wheels, 0.042, 0.2135)
	var old_us := Time.get_ticks_usec() - start
	motor.configure(profiles.stress.drivetrain)
	start = Time.get_ticks_usec()
	for i in range(iterations):
		motor.advance(wheels, 1.0 / 120.0, 0.042, 0.2135)
	var new_us := Time.get_ticks_usec() - start
	print("BENCHMARK ", JSON.stringify({"iterations": iterations, "legacy_us": old_us, "stress_us": new_us}))
	quit()

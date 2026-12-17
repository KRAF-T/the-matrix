extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func press(code: Key, down: bool) -> void:
	var event := InputEventKey.new()
	event.physical_keycode = code
	event.pressed = down
	Input.parse_input_event(event)

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	for stone in arena.stones:
		stone.freeze = true
		stone.collision_layer = 0
	var cases := [
		[Vector3(0, 0, -0.4), 0.0],
		[Vector3(0, 0, 0.4), PI],
		[Vector3(1.0, 0, 0), -PI / 2],
		[Vector3(-1.0, 0, 0), PI / 2],
	]
	for item in cases:
		arena.robot.global_position = item[0]
		arena.robot.rotation.y = item[1]
		await physics_frame
		press(KEY_UP, true)
		for i in range(120):
			await physics_frame
		press(KEY_UP, false)
		for side in [-1, 1]:
			# Outermost visual corners of the forward end of the jaw.
			var corner: Vector3 = arena.robot.global_transform * Vector3(side * 0.178, 0.055, -0.29)
			print("Jaw corner: ", corner)
			if absf(corner.x) > 1.5001 or absf(corner.z) > 1.0001:
				push_error("Jaw penetrates the table rim")
				quit(1)
				return
	# Rotation at the wall must not sweep either jaw through the border.
	press(KEY_LEFT, true)
	for i in range(60):
		await physics_frame
		for side in [-1, 1]:
			for z in [-0.29, -0.15]:
				var corner: Vector3 = arena.robot.global_transform * Vector3(side * 0.178, 0.055, z)
				if absf(corner.x) > 1.5001 or absf(corner.z) > 1.0001:
					push_error("Jaw penetrates the rim while turning")
					quit(1)
					return
	press(KEY_LEFT, false)
	quit(0)

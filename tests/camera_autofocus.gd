extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var world := Node3D.new()
	root.add_child(world)
	var body := StaticBody3D.new()
	world.add_child(body)
	body.position = Vector3(0, 0, -2.0)
	var shape := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = Vector3(1, 1, 0.1)
	shape.shape = box
	body.add_child(shape)
	var source := Camera3D.new()
	world.add_child(source)
	var stream = preload("res://camera_stream.gd").new()
	world.add_child(stream)
	stream.sources.append(source)
	stream.stream_camera_ids = ["test"]
	stream.camera_settings = {"test": {"effects": {"enabled": true}}}
	stream.add_capture_viewport(world.get_world_3d(), source, 0)
	stream.add_physical_output(0)
	var effects := {"focus": {"mode": "auto", "distance_m": 1.0, "response_m_s": 0.5,
		"blur_px_per_diopter": 5.0, "max_distance_m": 5.0, "max_blur_px": 8.0}}
	await physics_frame
	stream.update_focus(0, source.global_transform, effects, 0.0)
	var initial_blur: float = stream.focus_radii[0]
	stream.update_focus(0, source.global_transform, effects, 1.0)
	if absf(stream.focus_distances[0] - 1.5) > 0.001 or stream.focus_radii[0] >= initial_blur:
		push_error("Autofocus did not approach the actual target distance")
		quit(1)
		return
	print("Autofocus approaches a raycast target at the configured speed.")
	quit()

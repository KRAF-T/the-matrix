extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var args := OS.get_cmdline_user_args()
	var width := int(args[0])
	var height := int(args[1])
	var distance := float(args[2])
	var angle := float(args[3])
	var output := args[4]
	var background := float(args[5]) if args.size() > 5 else 1.0
	var viewport := SubViewport.new()
	viewport.size = Vector2i(width, height)
	viewport.own_world_3d = true
	viewport.render_target_update_mode = SubViewport.UPDATE_ALWAYS
	root.add_child(viewport)
	var scene := Node3D.new()
	viewport.add_child(scene)
	var env := WorldEnvironment.new()
	env.environment = Environment.new()
	env.environment.background_mode = Environment.BG_COLOR
	env.environment.background_color = Color(background, background, background)
	scene.add_child(env)
	var camera := Camera3D.new()
	camera.fov = 76.0
	camera.near = 0.01
	scene.add_child(camera)
	camera.make_current()
	var marker := MeshInstance3D.new()
	var quad := QuadMesh.new()
	quad.size = Vector2(0.1066666667, 0.1066666667)
	marker.mesh = quad
	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.albedo_texture = load("res://assets/tag-pierre.png")
	material.texture_filter = BaseMaterial3D.TEXTURE_FILTER_NEAREST
	marker.material_override = material
	marker.position = Vector3(0, 0, -distance)
	marker.rotation.x = deg_to_rad(angle)
	scene.add_child(marker)
	await process_frame
	RenderingServer.force_draw(false)
	var image := viewport.get_texture().get_image()
	if image.save_png(output + ".png") != OK:
		quit(1)
		return
	var points := [Vector3(-.04,.04,0), Vector3(.04,.04,0), Vector3(.04,-.04,0), Vector3(-.04,-.04,0)]
	var corners := []
	for point in points:
		var pixel := camera.unproject_position(marker.global_transform * point)
		corners.append([pixel.x, pixel.y])
	var file := FileAccess.open(output + ".json", FileAccess.WRITE)
	file.store_string(JSON.stringify({"corners": corners, "distance_m": distance, "angle_deg": angle, "width": width, "height": height}))
	print("Saved rendered marker and exact projected corners.")
	quit()

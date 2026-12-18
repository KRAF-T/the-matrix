extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var render := SubViewport.new()
	render.size = Vector2i(128, 128)
	render.own_world_3d = true
	render.render_target_update_mode = SubViewport.UPDATE_ALWAYS
	root.add_child(render)
	var scene := Node3D.new()
	render.add_child(scene)
	var environment := WorldEnvironment.new()
	environment.environment = Environment.new()
	environment.environment.background_mode = Environment.BG_COLOR
	environment.environment.background_color = Color.BLACK
	scene.add_child(environment)
	var camera := Camera3D.new()
	camera.projection = Camera3D.PROJECTION_ORTHOGONAL
	camera.size = 2.0
	camera.position = Vector3(0, 0, 4)
	scene.add_child(camera)
	camera.make_current()
	var body := AnimatableBody3D.new()
	body.sync_to_physics = false
	scene.add_child(body)
	var box := BoxMesh.new()
	box.size = Vector3(0.35, 1.6, 0.1)
	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.albedo_color = Color.WHITE
	var mesh := MeshInstance3D.new()
	mesh.mesh = box
	mesh.material_override = material
	body.add_child(mesh)
	body.position.x = -0.5
	await process_frame
	RenderingServer.force_draw(false)
	var before := ImageTexture.create_from_image(render.get_texture().get_image())
	body.position.x = 0.5
	await process_frame
	RenderingServer.force_draw(false)
	var after := ImageTexture.create_from_image(render.get_texture().get_image())
	var output := SubViewport.new()
	output.size = Vector2i(128, 128)
	output.disable_3d = true
	output.render_target_update_mode = SubViewport.UPDATE_ALWAYS
	root.add_child(output)
	var rect := ColorRect.new()
	rect.size = Vector2(128, 128)
	var shader := ShaderMaterial.new()
	shader.shader = load("res://camera_physical_effects.gdshader")
	shader.set_shader_parameter("current_image", after)
	shader.set_shader_parameter("previous_image", before)
	shader.set_shader_parameter("readout_s", 0.1)
	shader.set_shader_parameter("history_interval_s", 0.1)
	shader.set_shader_parameter("pixel_size", Vector2(1.0 / 128.0, 1.0 / 128.0))
	rect.material = shader
	output.add_child(rect)
	await process_frame
	RenderingServer.force_draw(false)
	var image := output.get_texture().get_image()
	var old_top := image.get_pixel(32, 24).r
	var old_bottom := image.get_pixel(32, 104).r
	var new_top := image.get_pixel(96, 24).r
	var new_bottom := image.get_pixel(96, 104).r
	if old_top < old_bottom + 0.3 or new_bottom < new_top + 0.3:
		push_error("3D motion samples not reflected in rolling rows: %s" % [[old_top, old_bottom, new_top, new_bottom]])
		quit(1)
		return
	shader.set_shader_parameter("readout_s", 0.0)
	shader.set_shader_parameter("exposure_s", 0.1)
	RenderingServer.force_draw(false)
	image = output.get_texture().get_image()
	var blur_old := image.get_pixel(32, 64).r
	var blur_new := image.get_pixel(96, 64).r
	if absf(blur_old - 0.5) > 0.1 or absf(blur_new - 0.5) > 0.1:
		push_error("Exposure blend did not include both scene positions: %s" % [[blur_old, blur_new]])
		quit(1)
		return
	print("Rolling rows and exposure blend reflect moving 3D geometry: %s; %s" % [[old_top, old_bottom, new_top, new_bottom], [blur_old, blur_new]])
	quit()

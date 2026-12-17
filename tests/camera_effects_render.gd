extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var view := SubViewport.new()
	view.size = Vector2i(64, 64)
	view.disable_3d = true
	view.render_target_update_mode = SubViewport.UPDATE_ALWAYS
	root.add_child(view)
	var current := Image.create(64, 64, false, Image.FORMAT_RGBA8)
	current.fill(Color.WHITE)
	var previous := Image.create(64, 64, false, Image.FORMAT_RGBA8)
	previous.fill(Color.BLACK)
	var mat := ShaderMaterial.new()
	mat.shader = load("res://camera_physical_effects.gdshader")
	mat.set_shader_parameter("current_image", ImageTexture.create_from_image(current))
	mat.set_shader_parameter("previous_image", ImageTexture.create_from_image(previous))
	mat.set_shader_parameter("history_interval_s", 0.1)
	mat.set_shader_parameter("readout_s", 0.1)
	mat.set_shader_parameter("pixel_size", Vector2(1.0 / 64.0, 1.0 / 64.0))
	var rect := ColorRect.new()
	rect.size = Vector2(64, 64)
	rect.material = mat
	view.add_child(rect)
	await process_frame
	RenderingServer.force_draw(false)
	var img := view.get_texture().get_image()
	var top := img.get_pixel(32, 4).r
	var bottom := img.get_pixel(32, 59).r
	if top > 0.2 or bottom < 0.8:
		push_error("Temporal row weights incorrect: %f %f" % [top, bottom])
		quit(1)
		return
	mat.set_shader_parameter("exposure_gain", 0.25)
	mat.set_shader_parameter("readout_s", 0.0)
	RenderingServer.force_draw(false)
	img = view.get_texture().get_image()
	var value := img.get_pixel(32, 32).r
	if absf(value - 0.25) > 0.03:
		push_error("Exposure gain incorrect: %f" % value)
		quit(1)
		return
	mat.set_shader_parameter("noise_std", 0.1)
	mat.set_shader_parameter("random_seed", 13.0)
	RenderingServer.force_draw(false)
	var first := view.get_texture().get_image().get_data()
	RenderingServer.force_draw(false)
	var repeated := view.get_texture().get_image().get_data()
	mat.set_shader_parameter("random_seed", 14.0)
	RenderingServer.force_draw(false)
	var changed := view.get_texture().get_image().get_data()
	if first != repeated or first == changed:
		push_error("Noise seed did not reproduce/change image")
		quit(1)
		return
	print("Rendered temporal row weighting, exposure gain and seeded noise verified.")
	quit()

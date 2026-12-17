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
	var grid := Image.create(64, 64, false, Image.FORMAT_RGBA8)
	grid.fill(Color.BLACK)
	for y in range(32):
		for x in range(32, 64):
			grid.set_pixel(x, y, Color.RED)
	mat.set_shader_parameter("current_image", ImageTexture.create_from_image(grid))
	mat.set_shader_parameter("history_interval_s", 0.0)
	mat.set_shader_parameter("noise_std", 0.0)
	mat.set_shader_parameter("exposure_gain", 1.0)
	mat.set_shader_parameter("crop_offset", Vector2(0.5, 0.0))
	mat.set_shader_parameter("crop_scale", Vector2(0.5, 0.5))
	RenderingServer.force_draw(false)
	var cropped := view.get_texture().get_image().get_pixel(32, 32)
	if cropped.r < 0.9 or cropped.g > 0.1:
		push_error("Crop sampled the wrong region: %s" % cropped)
		quit(1)
		return
	var point := Image.create(64, 64, false, Image.FORMAT_RGBA8)
	point.fill(Color.BLACK)
	for y in range(30, 35):
		for x in range(53, 58):
			point.set_pixel(x, y, Color.WHITE)
	mat.set_shader_parameter("current_image", ImageTexture.create_from_image(point))
	mat.set_shader_parameter("crop_offset", Vector2.ZERO)
	mat.set_shader_parameter("crop_scale", Vector2.ONE)
	mat.set_shader_parameter("focal_normalized", Vector2.ONE)
	mat.set_shader_parameter("radial", Vector3(0.8, 0.0, 0.0))
	RenderingServer.force_draw(false)
	var distorted := view.get_texture().get_image()
	var total := 0.0
	var weighted_x := 0.0
	for y in range(20, 45):
		for x in range(45, 64):
			var intensity := distorted.get_pixel(x, y).r
			total += intensity
			weighted_x += float(x) * intensity
	var centroid := weighted_x / total if total > 0 else -1.0
	var expected := 55.0 + 0.8 * pow(23.0, 3.0) / pow(64.0, 2.0)
	if absf(centroid - expected) > 1.0:
		push_error("Radial distortion disagrees with Brown-Conrady projection: %f vs %f" % [centroid, expected])
		quit(1)
		return
	print("Rendered temporal, exposure, seeded noise, crop and radial distortion verified.")
	quit()

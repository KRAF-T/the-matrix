extends Node

var frame_size := Vector2i(640, 360)
const FPS := 30
const JPEG_QUALITY := 0.85
const SENSOR_SHADER = preload("res://sensor_exposure.gdshader")
const SENSOR_SAMPLES := 7
const EXPOSURE_S := 0.012
const READOUT_S := 0.020

var server := TCPServer.new()
var peer: StreamPeerTCP
var viewports: Array[SubViewport] = []
var capture_cameras: Array[Camera3D] = []
var sources: Array[Camera3D] = []
var sensor_outputs: Array[SubViewport] = []
var samples_per_frame := 1
var seek: Callable
var get_lidar: Callable
var live_time: Callable
var frame_id := 0
var next_frame_usec := 0
var capturing := false
var capture_time := 0.0
var capture_monotonic_us := 0
var captured_lidar: Dictionary
var pending := PackedByteArray()
var sent := 0
var physics_capture := false
var latest_packet := PackedByteArray()
var latest_sequence := -1
var delivered_sequence := -1
var capture_sequences := {}
var stream_camera_ids: Array = []
var session_id := ""
var camera_settings: Dictionary = {}


func start(port: int, world: World3D, source_cameras: Array[Camera3D],
		set_simulation_time: Callable, sensor_effects: bool, lidar_callback := Callable(),
		live_clock := Callable(), scheduled_capture := false, camera_ids: Array = [], session := "", resolution := Vector2i(640, 360), per_camera := {}) -> Error:
	var error := server.listen(port, "127.0.0.1")
	if error != OK:
		return error
	frame_size = resolution
	camera_settings = per_camera
	physics_capture = scheduled_capture
	stream_camera_ids = camera_ids if not camera_ids.is_empty() else ["central", "lateral", "robot"]
	session_id = session
	sources = source_cameras
	seek = set_simulation_time
	get_lidar = lidar_callback
	live_time = live_clock
	samples_per_frame = SENSOR_SAMPLES if sensor_effects else 1
	for _sample in range(samples_per_frame):
		for camera_index in range(sources.size()):
			add_capture_viewport(world, sources[camera_index], camera_index)
	if sensor_effects:
		for camera_index in range(sources.size()):
			add_sensor_output(camera_index)
		print("Capteur simulé : exposition %.0f ms, lecture %.0f ms, %d échantillons" % [
			EXPOSURE_S * 1000, READOUT_S * 1000, samples_per_frame])
	RenderingServer.frame_post_draw.connect(collect_frame)
	print("Flux Eurobot : 127.0.0.1:%d (%dx%d, %d Hz simulés)" % [
		port, frame_size.x, frame_size.y, FPS])
	return OK


func add_capture_viewport(world: World3D, source: Camera3D, camera_index: int) -> void:
	var viewport := SubViewport.new()
	viewport.world_3d = world
	var dimensions: Array = camera_settings.get(stream_camera_ids[camera_index], {}).get("resolution_px", [frame_size.x, frame_size.y])
	viewport.size = Vector2i(int(dimensions[0]), int(dimensions[1]))
	viewport.render_target_update_mode = SubViewport.UPDATE_DISABLED
	add_child(viewport)
	var camera := Camera3D.new()
	camera.fov = source.fov
	camera.near = source.near
	camera.far = source.far
	viewport.add_child(camera)
	camera.make_current()
	viewports.append(viewport)
	capture_cameras.append(camera)


func add_sensor_output(camera_index: int) -> void:
	var viewport := SubViewport.new()
	viewport.disable_3d = true
	viewport.size = frame_size
	viewport.render_target_update_mode = SubViewport.UPDATE_DISABLED
	add_child(viewport)
	var canvas := ColorRect.new()
	canvas.size = Vector2(frame_size)
	var sensor := ShaderMaterial.new()
	sensor.shader = SENSOR_SHADER
	sensor.set_shader_parameter("readout_fraction", READOUT_S / (READOUT_S + EXPOSURE_S))
	for sample in range(SENSOR_SAMPLES):
		var index := sample * sources.size() + camera_index
		sensor.set_shader_parameter("sample_%d" % sample, viewports[index].get_texture())
	canvas.material = sensor
	viewport.add_child(canvas)
	sensor_outputs.append(viewport)


func _process(_delta: float) -> void:
	if peer == null:
		if not server.is_connection_available():
			return
		peer = server.take_connection()
		peer.set_no_delay(true)
		if not physics_capture:
			frame_id = 0
		delivered_sequence = -1
		next_frame_usec = Time.get_ticks_usec()

	if peer.poll() != OK or peer.get_status() != StreamPeerTCP.STATUS_CONNECTED:
		disconnect_client()
		return
	if not pending.is_empty():
		send_pending()
		return
	if physics_capture:
		if latest_sequence > delivered_sequence and not latest_packet.is_empty():
			pending = latest_packet
			delivered_sequence = latest_sequence
			send_pending()
		return
	var now := Time.get_ticks_usec()
	if capturing or now < next_frame_usec:
		return

	var frame_time: float = live_time.call() if live_time.is_valid() else float(frame_id) / FPS
	if not live_time.is_valid():
		seek.call(frame_time)
	capture_time = frame_time
	if get_lidar.is_valid():
		captured_lidar = get_lidar.call().duplicate(true)
	if sensor_outputs.is_empty():
		arm_capture(0)
	else:
		var capture_span := READOUT_S + EXPOSURE_S
		for sample in range(samples_per_frame):
			var fraction := float(sample) / (samples_per_frame - 1)
			seek.call(maxf(0.0, frame_time + (fraction - 0.5) * capture_span), true)
			arm_capture(sample)
			RenderingServer.force_draw(false)
		seek.call(frame_time, true)
		for output in sensor_outputs:
			output.render_target_update_mode = SubViewport.UPDATE_ONCE
	capturing = true
	next_frame_usec = maxi(now, next_frame_usec + roundi(1_000_000.0 / FPS))
	# Les sous-vues restent capturables quand une autre fenêtre masque Godot.
	RenderingServer.force_draw(false)


func acquire_physics(time: float, sequences: Dictionary) -> void:
	# Skip a scheduled observation if rendering is still busy. Never synthesize frames.
	if not physics_capture or capturing or DisplayServer.get_name() == "headless":
		return
	capture_sequences = sequences.duplicate()
	frame_id += 1
	capture_time = time
	capture_monotonic_us = Time.get_ticks_usec()
	if get_lidar.is_valid():
		captured_lidar = get_lidar.call().duplicate(true)
	for camera_index in range(sources.size()):
		if stream_camera_ids[camera_index] in capture_sequences:
			capture_cameras[camera_index].global_transform = sources[camera_index].global_transform
			viewports[camera_index].render_target_update_mode = SubViewport.UPDATE_ONCE
	capturing = true
	RenderingServer.force_draw(false)


func arm_capture(sample: int) -> void:
	for camera_index in range(sources.size()):
		var index := sample * sources.size() + camera_index
		capture_cameras[index].global_transform = sources[camera_index].global_transform
		viewports[index].render_target_update_mode = SubViewport.UPDATE_ONCE


func collect_frame() -> void:
	if not capturing:
		return
	capturing = false

	if physics_capture:
		collect_versioned_frame()
		return
	# Legacy EVT1/EVT2 remains unchanged.
	var packet := StreamPeerBuffer.new()
	packet.put_data(("EVT2" if get_lidar.is_valid() else "EVT1").to_ascii_buffer())
	packet.put_u64(frame_id)
	packet.put_double(capture_time)
	var images: Array[PackedByteArray] = []
	var outputs := viewports if sensor_outputs.is_empty() else sensor_outputs
	for index in range(outputs.size()):
		var viewport: SubViewport = outputs[index]
		var jpeg := viewport.get_texture().get_image().save_jpg_to_buffer(JPEG_QUALITY)
		if jpeg.is_empty():
			push_error("Échec du rendu d'une caméra.")
			disconnect_client()
			return
		images.append(jpeg)
		packet.put_u32(jpeg.size())
	for jpeg in images:
		packet.put_data(jpeg)
	if get_lidar.is_valid():
		var scan: Dictionary = captured_lidar
		var distances: PackedFloat32Array = scan.distances
		packet.put_double(scan.time)
		packet.put_u32(distances.size())
		for distance in distances:
			packet.put_float(distance)
	pending = packet.data_array
	frame_id += 1
	send_pending()


# EVT5: magic, little-endian u32 JSON length, UTF-8 envelope, then JPEG payloads.
func collect_versioned_frame() -> void:
	var descriptors: Array[Dictionary] = []
	var payloads: Array[PackedByteArray] = []
	for index in range(sources.size()):
		var id: String = stream_camera_ids[index]
		if not id in capture_sequences:
			continue
		var jpeg := viewports[index].get_texture().get_image().save_jpg_to_buffer(float(camera_settings.get(id, {}).get("jpeg_quality", JPEG_QUALITY)))
		if jpeg.is_empty():
			push_error("Échec du rendu d'une caméra.")
			return
		payloads.append(jpeg)
		descriptors.append({"sensor_id": id, "sequence": capture_sequences[id],
			"frame_id": "camera_" + id, "acquisition_time_s": capture_time,
			"acquisition_monotonic_us": capture_monotonic_us, "valid": true,
			"schema_version": 1, "session_id": session_id,
			"calibration_id": "sim_%s_%dx%d_v1%s" % [id, viewports[index].size.x, viewports[index].size.y, camera_settings.get(id, {}).get("calibration_suffix", "")], "encoding": "jpeg",
			"width": viewports[index].size.x, "height": viewports[index].size.y, "payload_size": jpeg.size()})
	var scan: Dictionary = captured_lidar
	var envelope := {"schema_version": 1, "session_id": session_id, "sequence": frame_id,
		"acquisition_time_s": capture_time, "acquisition_monotonic_us": capture_monotonic_us,
		"cameras": descriptors, "lidar": {"time_s": scan.get("time", 0.0),
			"monotonic_us": scan.get("monotonic_us", 0), "distances": Array(scan.get("distances", []))}}
	var bytes := JSON.stringify(envelope).to_utf8_buffer()
	var packet := StreamPeerBuffer.new()
	packet.put_data("EVT5".to_ascii_buffer())
	packet.put_u32(bytes.size())
	packet.put_data(bytes)
	for jpeg in payloads:
		packet.put_data(jpeg)
	latest_packet = packet.data_array
	latest_sequence = frame_id


func send_pending() -> void:
	var result := peer.put_partial_data(pending.slice(sent))
	if result[0] != OK:
		disconnect_client()
		return
	sent += int(result[1])
	if sent == pending.size():
		pending.clear()
		sent = 0


func disconnect_client() -> void:
	if peer != null:
		peer.disconnect_from_host()
	peer = null
	pending.clear()
	sent = 0
	capturing = false

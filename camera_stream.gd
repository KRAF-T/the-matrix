extends Node

var frame_size := Vector2i(640, 360)
const FPS := 30
const JPEG_QUALITY := 0.85
const SENSOR_SHADER = preload("res://sensor_exposure.gdshader")
const PHYSICAL_SHADER = preload("res://camera_physical_effects.gdshader")
const SENSOR_SAMPLES := 7
const EXPOSURE_S := 0.012
const READOUT_S := 0.020

var server := TCPServer.new()
var peer: StreamPeerTCP
var auth_token := ""
var authenticated := false
var auth_buffer := PackedByteArray()
var auth_deadline_us := 0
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
var lossless_recording := false
var recording_cameras_enabled := false
const RECORDING_TIMEOUT_US := 30_000_000
var recording_deadline_us := 0
var recording_terminal := false
var recording_failure := ""
var recording_failure_callback := Callable()
var physics_capture := false
var latest_packet := PackedByteArray()
var latest_sequence := -1
## SIMULATION-BATCH-SCALE-001: packets fully written on the current connection (the consumer acknowledges as many).
var listen_port := 0
var sent_packets := 0
var delivered_sequence := -1
var capture_sequences := {}
var stream_camera_ids: Array = []
var session_id := ""
var match_session_id := ""
var owner_id := ""
## Dashboard tap: (owner, camera id, descriptor, capture viewport). GPU texture only, no image copy.
var frame_tap := Callable()
var tap_owner := ""
## Dashboard tap: (owner, [{id, sequence, time}]) called once a packet has been fully written to the
## program's socket, i.e. the frames the program actually received (as opposed to captured).
var delivery_tap := Callable()
var pending_meta: Array = []
var latest_meta: Array = []
var shared_meta: Array = []
# Shared camera fan-out uses one bounded latest-packet slot per subscriber.
var shared_target: Node
## Distributed perception (DISTRIBUTED-PERCEPTION-001): beacon camera id -> CameraStream of that beacon's
## computer. Each capture of such a camera is copied to its beacon port (latest-frame slot, no extra render).
var beacon_targets: Dictionary = {}
## Camera ids captured and rendered for the beacons but withheld from this (robot) stream.
var withheld_camera_ids: Array = []
## Team station (PAMI integration): fixed-camera frames of each capture are copied to this stream.
var station_target: Node
var station_camera_ids: Array = []
var shared_pending := PackedByteArray()
var shared_overwrites := 0
var prefer_shared := false
var camera_settings: Dictionary = {}
var camera_truth_callback := Callable()
var observation_camera_callback := Callable()
var observation_camera_finished := Callable()
var observation_camera_failure := Callable()
var physical_outputs: Array = []
var physical_materials: Array = []
var history_textures: Array = []
var history_times: Array = []
var focus_distances: Array = []
var focus_times: Array = []
var focus_radii: Array = []
var effect_phase := 0
## Timing probe shared with the arena (perf_probe.gd); null outside the arena.
var perf: RefCounted
## Arena (isolate_camera_draws): captures are drawn once per physics tick without the main window.
var arena_draws: Node


func timed_force_draw(tag: String) -> void:
	if arena_draws != null and arena_draws.isolate_camera_draws and tag in ["capture", "effects"]:
		if tag == "capture":
			arena_draws.request_camera_draw(tag)
		else:
			arena_draws.isolated_force_draw(tag)
		return
	var start := Time.get_ticks_usec()
	RenderingServer.force_draw(false)
	if perf != null and perf.enabled:
		perf.add("force_draw_ms." + tag, (Time.get_ticks_usec() - start) / 1000.0)
		perf.count("force_draws")


func start(port: int, world: World3D, source_cameras: Array[Camera3D],
		set_simulation_time: Callable, sensor_effects: bool, lidar_callback := Callable(),
		live_clock := Callable(), scheduled_capture := false, camera_ids: Array = [], session := "", resolution := Vector2i(640, 360), per_camera := {}, truth_callback := Callable(), match_session := "", owner := "", token := "") -> Error:
	var error := server.listen(port, "127.0.0.1")
	if error != OK:
		return error
	listen_port = port
	frame_size = resolution
	camera_settings = per_camera
	camera_truth_callback = truth_callback
	physics_capture = scheduled_capture
	stream_camera_ids = camera_ids if not camera_ids.is_empty() else ["central", "lateral", "robot"]
	session_id = session
	match_session_id = match_session
	owner_id = owner
	auth_token = token
	sources = source_cameras
	seek = set_simulation_time
	get_lidar = lidar_callback
	live_time = live_clock
	samples_per_frame = SENSOR_SAMPLES if sensor_effects else 1
	for _sample in range(samples_per_frame):
		for camera_index in range(sources.size()):
			add_capture_viewport(world, sources[camera_index], camera_index)
	if physics_capture:
		for camera_index in range(sources.size()):
			add_physical_output(camera_index)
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
	var dimensions: Array = camera_settings.get(stream_camera_ids[camera_index], {}).get("render_resolution_px", camera_settings.get(stream_camera_ids[camera_index], {}).get("resolution_px", [frame_size.x, frame_size.y]))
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


func add_physical_output(index: int) -> void:
	var settings: Dictionary = camera_settings.get(stream_camera_ids[index], {})
	var effects: Dictionary = settings.get("effects", {})
	history_textures.append(null)
	history_times.append(-1.0)
	var focus: Dictionary = effects.get("focus", {})
	focus_distances.append(float(focus.get("distance_m", 1.0)))
	focus_times.append(-1.0)
	focus_radii.append(float(effects.get("focus_radius_px", 0.0)) if bool(effects.get("enabled", false)) else 0.0)
	if not bool(effects.get("enabled", false)) and settings.get("crop", {}).is_empty():
		physical_outputs.append(null)
		physical_materials.append(null)
		return
	if not bool(effects.get("enabled", false)):
		effects = {}
	var viewport := SubViewport.new()
	viewport.disable_3d = true
	var dimensions: Array = settings.get("resolution_px", [frame_size.x, frame_size.y])
	viewport.size = Vector2i(int(dimensions[0]), int(dimensions[1]))
	viewport.render_target_update_mode = SubViewport.UPDATE_DISABLED
	add_child(viewport)
	var rect := ColorRect.new()
	rect.size = Vector2(viewport.size)
	var material := ShaderMaterial.new()
	material.shader = PHYSICAL_SHADER
	material.set_shader_parameter("current_image", viewports[index].get_texture())
	var crop: Dictionary = settings.get("crop", {})
	var ref: Array = crop.get("reference_resolution_px", [viewport.size.x, viewport.size.y])
	var rect_crop: Array = crop.get("rect_px", [0, 0, ref[0], ref[1]])
	var focal := float(ref[1]) / (2.0 * tan(deg_to_rad(sources[index].fov) / 2.0))
	material.set_shader_parameter("focal_normalized", Vector2(focal / float(ref[0]), focal / float(ref[1])))
	material.set_shader_parameter("crop_offset", Vector2(float(rect_crop[0]) / float(ref[0]), float(rect_crop[1]) / float(ref[1])))
	material.set_shader_parameter("crop_scale", Vector2(float(rect_crop[2]) / float(ref[0]), float(rect_crop[3]) / float(ref[1])))
	var coeffs: Array = effects.get("distortion", [0.0, 0.0, 0.0, 0.0, 0.0])
	material.set_shader_parameter("radial", Vector3(float(coeffs[0]), float(coeffs[1]), float(coeffs[4])))
	material.set_shader_parameter("tangential", Vector2(float(coeffs[2]), float(coeffs[3])))
	material.set_shader_parameter("exposure_gain", float(effects.get("exposure_gain", 1.0)))
	material.set_shader_parameter("noise_std", float(effects.get("noise_std", 0.0)))
	material.set_shader_parameter("focus_radius_px", float(effects.get("focus_radius_px", 0.0)))
	material.set_shader_parameter("pixel_size", Vector2(1.0 / viewports[index].size.x, 1.0 / viewports[index].size.y))
	material.set_shader_parameter("readout_s", float(effects.get("readout_s", 0.0)))
	material.set_shader_parameter("exposure_s", float(effects.get("exposure_s", 0.0)))
	rect.material = material
	viewport.add_child(rect)
	physical_outputs.append(viewport)
	physical_materials.append(material)


func render_physical_effects() -> void:
	if not capturing or effect_phase != 1:
		return
	effect_phase = 2
	for index in range(sources.size()):
		var id: String = stream_camera_ids[index]
		if not id in capture_sequences or physical_outputs[index] == null:
			continue
		var material: ShaderMaterial = physical_materials[index]
		var image := viewports[index].get_texture().get_image()
		var current := ImageTexture.create_from_image(image)
		material.set_shader_parameter("previous_image", current if history_textures[index] == null else history_textures[index])
		material.set_shader_parameter("history_interval_s", 0.0 if history_times[index] < 0.0 else capture_time - history_times[index])
		var effects: Dictionary = camera_settings[id].get("effects", {})
		if not bool(effects.get("enabled", false)):
			effects = {}
		var variation := float(effects.get("exposure_variation", 0.0))
		var variation_hz := float(effects.get("exposure_variation_hz", 1.0))
		var gain := float(effects.get("exposure_gain", 1.0)) * maxf(0.0, 1.0 + variation * sin(TAU * variation_hz * capture_time))
		material.set_shader_parameter("exposure_gain", gain)
		material.set_shader_parameter("focus_radius_px", focus_radii[index])
		material.set_shader_parameter("random_seed", float(int(camera_settings[id].get("noise_seed", 0)) + int(capture_sequences[id]) * 17))
		history_textures[index] = current
		history_times[index] = capture_time
		physical_outputs[index].render_target_update_mode = SubViewport.UPDATE_ONCE
	timed_force_draw("effects")


func _process(_delta: float) -> void:
	if lossless_recording and recording_deadline_us > 0 and Time.get_ticks_usec() >= recording_deadline_us:
		abort_recording("camera capture or delivery timed out")
	if not recording_failure.is_empty():
		return
	if peer == null:
		if lossless_recording and recording_terminal:
			return
		if not server.is_connection_available():
			return
		peer = server.take_connection()
		peer.set_no_delay(true)
		authenticated = auth_token.is_empty()
		auth_buffer.clear()
		auth_deadline_us = Time.get_ticks_usec() + 5000000
		if lossless_recording and recording_cameras_enabled and not recording_terminal and not capturing and pending.is_empty() and latest_sequence <= delivered_sequence:
			recording_deadline_us = 0
			get_tree().paused = false
		if not physics_capture:
			frame_id = 0
		delivered_sequence = -1
		sent_packets = 0
		next_frame_usec = Time.get_ticks_usec()

	if peer.poll() != OK or peer.get_status() != StreamPeerTCP.STATUS_CONNECTED:
		disconnect_client()
		return
	if not authenticated:
		if Time.get_ticks_usec() >= auth_deadline_us:
			disconnect_client()
			return
		var available := peer.get_available_bytes()
		if available > 4096 - auth_buffer.size():
			disconnect_client()
			return
		if available > 0:
			var result := peer.get_data(available)
			if result[0] != OK:
				disconnect_client()
				return
			auth_buffer.append_array(result[1])
			if auth_buffer.size() > 4096:
				disconnect_client()
				return
			var newline := auth_buffer.find(10)
			if newline >= 0:
				var request: Variant = JSON.parse_string(auth_buffer.slice(0, newline).get_string_from_utf8())
				if newline != auth_buffer.size() - 1 or not request is Dictionary or request.get("action") != "authenticate" or request.get("token") != auth_token:
					disconnect_client()
					return
				authenticated = true
				auth_buffer.clear()
		return
	if not pending.is_empty():
		send_pending()
		return
	if physics_capture:
		# A subscriber of the shared central camera has two packet sources (its private frame and the shared
		# frame). Both are drained in the same render frame: sending one per frame would cap that team at half
		# the acquisition rate whenever rendering is slower than twice the camera rate, while the owner of the
		# shared camera (one combined packet) would not be affected.
		for _packet_slot in range(2):
			if not pending.is_empty():
				break
			var private_ready := latest_sequence > delivered_sequence and not latest_packet.is_empty()
			if not shared_pending.is_empty() and (prefer_shared or not private_ready):
				pending = shared_pending
				pending_meta = shared_meta
				shared_pending = PackedByteArray()
				prefer_shared = false
				send_pending()
			elif private_ready:
				pending = latest_packet
				pending_meta = latest_meta
				delivered_sequence = latest_sequence
				prefer_shared = true
				send_pending()
			else:
				break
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
			timed_force_draw("legacy_sample")
		seek.call(frame_time, true)
		for output in sensor_outputs:
			output.render_target_update_mode = SubViewport.UPDATE_ONCE
	capturing = true
	next_frame_usec = maxi(now, next_frame_usec + roundi(1_000_000.0 / FPS))
	# Les sous-vues restent capturables quand une autre fenêtre masque Godot.
	timed_force_draw("legacy")


func acquire_physics(time: float, sequences: Dictionary) -> void:
	# Skip a scheduled observation if rendering is still busy. Never synthesize frames.
	if not physics_capture or capturing or DisplayServer.get_name() == "headless":
		return
	capture_sequences = sequences.duplicate()
	frame_id += 1
	capture_time = time
	# Every camera stream is a child of the arena, whose sensor clock it follows (virtual under --virtual-clock).
	var host := get_parent()
	capture_monotonic_us = host.sensor_ticks_usec() if host != null and host.has_method("sensor_ticks_usec") else Time.get_ticks_usec()
	if get_lidar.is_valid():
		captured_lidar = get_lidar.call().duplicate(true)
	for camera_index in range(sources.size()):
		if stream_camera_ids[camera_index] in capture_sequences:
			var transform := sources[camera_index].global_transform
			var effects: Dictionary = camera_settings.get(stream_camera_ids[camera_index], {}).get("effects", {})
			if bool(effects.get("enabled", false)):
				var vibration := float(effects.get("vibration_rad", 0.0))
				var frequency := float(effects.get("vibration_hz", 0.0))
				transform.basis = transform.basis * Basis(Vector3.RIGHT, vibration * sin(TAU * frequency * time))
			capture_cameras[camera_index].global_transform = transform
			capture_cameras[camera_index].force_update_transform()
			if bool(effects.get("enabled", false)) and effects.has("focus"):
				update_focus(camera_index, transform, effects, time)
			viewports[camera_index].render_target_update_mode = SubViewport.UPDATE_ONCE
			if camera_truth_callback.is_valid():
				camera_truth_callback.call(stream_camera_ids[camera_index], int(capture_sequences[stream_camera_ids[camera_index]]), capture_cameras[camera_index], time)
	capturing = true
	if lossless_recording and recording_cameras_enabled:
		get_tree().paused = true
		recording_deadline_us = Time.get_ticks_usec() + RECORDING_TIMEOUT_US
	effect_phase = 0
	for index in range(sources.size()):
		if stream_camera_ids[index] in capture_sequences and physical_outputs[index] != null:
			effect_phase = 1
			break
	timed_force_draw("capture")


func update_focus(index: int, camera_transform: Transform3D, effects: Dictionary, time: float) -> void:
	# A center-ray rangefinder is an approximation, not the hardware AF algorithm.
	var focus: Dictionary = effects.get("focus", {})
	var maximum := float(focus.get("max_distance_m", 5.0))
	var origin := camera_transform.origin
	var query := PhysicsRayQueryParameters3D.create(origin, origin - camera_transform.basis.z * maximum)
	query.collide_with_bodies = true
	var hit: Dictionary = viewports[index].world_3d.direct_space_state.intersect_ray(query)
	var target := maximum if hit.is_empty() else maxf(0.01, origin.distance_to(hit.position))
	var distance: float = focus_distances[index]
	if str(focus.get("mode", "fixed")) == "auto":
		var elapsed := 0.0 if focus_times[index] < 0.0 else maxf(0.0, time - focus_times[index])
		distance = move_toward(distance, target, float(focus.get("response_m_s", 1.0)) * elapsed)
	focus_distances[index] = distance
	focus_times[index] = time
	var defocus := absf(1.0 / maxf(0.01, distance) - 1.0 / target)
	focus_radii[index] = minf(float(focus.get("max_blur_px", 8.0)),
		float(effects.get("focus_radius_px", 0.0)) + float(focus.get("blur_px_per_diopter", 2.0)) * defocus)


func arm_capture(sample: int) -> void:
	for camera_index in range(sources.size()):
		var index := sample * sources.size() + camera_index
		capture_cameras[index].global_transform = sources[camera_index].global_transform
		viewports[index].render_target_update_mode = SubViewport.UPDATE_ONCE


func collect_frame() -> void:
	if not capturing:
		return
	if physics_capture and effect_phase == 1:
		call_deferred("render_physical_effects")
		return
	capturing = false

	if physics_capture:
		effect_phase = 0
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
func encode_camera(output: SubViewport, id: String) -> PackedByteArray:
	var texture := output.get_texture()
	if texture == null:
		return PackedByteArray()
	var image := texture.get_image()
	if image == null or image.is_empty():
		return PackedByteArray()
	return image.save_jpg_to_buffer(float(camera_settings.get(id, {}).get("jpeg_quality", JPEG_QUALITY)))


func collect_versioned_frame() -> void:
	var encode_start := Time.get_ticks_usec()
	collect_versioned_frame_body()
	if perf != null and perf.enabled:
		perf.add("camera_collect_ms", (Time.get_ticks_usec() - encode_start) / 1000.0)


func collect_versioned_frame_body() -> void:
	var descriptors: Array[Dictionary] = []
	var payloads: Array[PackedByteArray] = []
	for index in range(sources.size()):
		var id: String = stream_camera_ids[index]
		if not id in capture_sequences:
			continue
		var output: SubViewport = physical_outputs[index] if physical_outputs[index] != null else viewports[index]
		var jpeg := encode_camera(output, id)
		if jpeg.is_empty():
			push_error("Échec du rendu d'une caméra.")
			if observation_camera_failure.is_valid():
				observation_camera_failure.call("camera JPEG encoding failed")
			if lossless_recording:
				abort_recording("camera JPEG encoding failed")
			return
		payloads.append(jpeg)
		descriptors.append({"sensor_id": id, "sequence": capture_sequences[id],
			"frame_id": "camera_" + id, "acquisition_time_s": capture_time,
			"acquisition_monotonic_us": capture_monotonic_us, "valid": true,
			"schema_version": 1, "session_id": session_id,
			"calibration_id": "sim_%s_%dx%d_v1%s" % [camera_settings.get(id, {}).get("calibration_label", id), output.size.x, output.size.y, camera_settings.get(id, {}).get("calibration_suffix", "")], "encoding": "jpeg",
			"width": output.size.x, "height": output.size.y, "payload_size": jpeg.size()})
		var host := get_parent()
		if host != null and host.get("tick_log") != null:
			host.tick_log.camera(self, descriptors.back(), jpeg)
		if frame_tap.is_valid():
			frame_tap.call(tap_owner, id, descriptors.back(), output)
	if not match_session_id.is_empty():
		for descriptor in descriptors:
			descriptor["match_session_id"] = match_session_id
			descriptor["owner_id"] = "shared" if descriptor.sensor_id == "central" and shared_target != null else owner_id
	if observation_camera_callback.is_valid():
		for i in range(descriptors.size()):
			observation_camera_callback.call(descriptors[i], payloads[i])
	# The team station sees every fixed camera of the team, including those withheld from the robot below.
	if station_target != null:
		var station_descriptors: Array[Dictionary] = []
		var station_payloads: Array[PackedByteArray] = []
		for i in range(descriptors.size()):
			if descriptors[i].sensor_id in station_camera_ids:
				station_descriptors.append(descriptors[i])
				station_payloads.append(payloads[i])
		if not station_descriptors.is_empty():
			station_target.accept_station_frame(station_descriptors, station_payloads)
	if not beacon_targets.is_empty():
		var kept_descriptors: Array[Dictionary] = []
		var kept_payloads: Array[PackedByteArray] = []
		for i in range(descriptors.size()):
			var target: Node = beacon_targets.get(descriptors[i].sensor_id)
			if target != null:
				target.accept_shared_camera(descriptors[i], payloads[i])
			if not descriptors[i].sensor_id in withheld_camera_ids:
				kept_descriptors.append(descriptors[i])
				kept_payloads.append(payloads[i])
		descriptors = kept_descriptors
		payloads = kept_payloads
		if descriptors.is_empty():
			if observation_camera_finished.is_valid():
				observation_camera_finished.call()
			return
	if shared_target != null:
		# Both owners receive the shared central camera through the same latest-frame slot, so neither is
		# favoured: it is not part of the renderer's private packet, which a slow delivery could overwrite.
		var private_descriptors: Array[Dictionary] = []
		var private_payloads: Array[PackedByteArray] = []
		for i in range(descriptors.size()):
			if descriptors[i].sensor_id == "central":
				shared_target.accept_shared_camera(descriptors[i], payloads[i])
				accept_shared_camera(descriptors[i], payloads[i])
			else:
				private_descriptors.append(descriptors[i])
				private_payloads.append(payloads[i])
		descriptors = private_descriptors
		payloads = private_payloads
		if descriptors.is_empty():
			if observation_camera_finished.is_valid():
				observation_camera_finished.call()
			return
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
	latest_meta = []
	for descriptor in descriptors:
		latest_meta.append({"id": descriptor.sensor_id, "sequence": descriptor.sequence, "time": descriptor.acquisition_time_s})
	if observation_camera_finished.is_valid():
		observation_camera_finished.call()


func accept_shared_camera(descriptor: Dictionary, jpeg: PackedByteArray) -> void:
	# One render and JPEG encoding, independently delivered to the second owner.
	# A slow subscriber can lose frames; overwrite count exposes that loss.
	var item := descriptor.duplicate(true)
	item["session_id"] = session_id
	var envelope := {"schema_version": 1, "session_id": session_id,
		"sequence": item.sequence, "acquisition_time_s": item.acquisition_time_s,
		"acquisition_monotonic_us": item.acquisition_monotonic_us,
		"cameras": [item], "lidar": {"time_s": 0.0, "monotonic_us": 0, "distances": []}}
	var bytes := JSON.stringify(envelope).to_utf8_buffer()
	var packet := StreamPeerBuffer.new()
	packet.put_data("EVT5".to_ascii_buffer())
	packet.put_u32(bytes.size())
	packet.put_data(bytes)
	packet.put_data(jpeg)
	if not shared_pending.is_empty():
		shared_overwrites += 1
	shared_pending = packet.data_array
	shared_meta = [{"id": item.sensor_id, "sequence": item.sequence, "time": item.acquisition_time_s}]


func accept_station_frame(source_descriptors: Array[Dictionary], jpegs: Array[PackedByteArray]) -> void:
	# Latest-frame slot, like the shared camera: a slow station loses frames (counted in shared_overwrites).
	var items := []
	for descriptor in source_descriptors:
		var item: Dictionary = descriptor.duplicate(true)
		item["session_id"] = session_id
		item.erase("match_session_id")
		item.erase("owner_id")
		items.append(item)
	var first: Dictionary = items[0]
	var envelope := {"schema_version": 1, "session_id": session_id, "sequence": first.sequence,
		"acquisition_time_s": first.acquisition_time_s, "acquisition_monotonic_us": first.acquisition_monotonic_us,
		"cameras": items, "lidar": {"time_s": 0.0, "monotonic_us": 0, "distances": []}}
	var bytes := JSON.stringify(envelope).to_utf8_buffer()
	var packet := StreamPeerBuffer.new()
	packet.put_data("EVT5".to_ascii_buffer())
	packet.put_u32(bytes.size())
	packet.put_data(bytes)
	for jpeg in jpegs:
		packet.put_data(jpeg)
	if not shared_pending.is_empty():
		shared_overwrites += 1
	shared_pending = packet.data_array
	shared_meta = []
	for item in items:
		shared_meta.append({"id": item.sensor_id, "sequence": item.sequence, "time": item.acquisition_time_s})


func send_pending() -> void:
	var result := peer.put_partial_data(pending.slice(sent))
	if result[0] != OK:
		disconnect_client()
		return
	sent += int(result[1])
	if sent == pending.size():
		pending.clear()
		sent = 0
		sent_packets += 1
		if delivery_tap.is_valid() and not pending_meta.is_empty():
			delivery_tap.call(tap_owner, pending_meta)
		pending_meta = []
		finish_recording_delivery()


## True when nothing of the current instant is still being captured or written. ``wanted``: a program reads this port.
func delivery_idle(wanted: bool) -> bool:
	if capturing or server.is_connection_available():
		return false
	if peer == null:
		return not wanted
	if not authenticated or not pending.is_empty() or not shared_pending.is_empty():
		return false
	return not (physics_capture and latest_sequence > delivered_sequence and not latest_packet.is_empty())


func finish_recording_delivery() -> void:
	if lossless_recording and recording_cameras_enabled and not capturing and latest_sequence <= delivered_sequence:
		recording_deadline_us = 0
		if not recording_terminal:
			get_tree().paused = false


func disconnect_client() -> void:
	if lossless_recording and recording_cameras_enabled and recording_failure.is_empty() and (not recording_terminal or capturing or not pending.is_empty() or latest_sequence > delivered_sequence):
		abort_recording("camera client disconnected")
	if peer != null:
		peer.disconnect_from_host()
	peer = null
	pending.clear()
	sent = 0
	# The controller's viewing socket is independent of the authoritative
	# recording capture; preserve any in-flight rendering on disconnect.
	if not observation_camera_callback.is_valid():
		capturing = false


func abort_recording(reason: String) -> void:
	if not recording_failure.is_empty():
		return
	recording_failure = reason
	recording_terminal = true
	recording_deadline_us = 0
	capturing = false
	pending.clear()
	latest_packet.clear()
	if recording_failure_callback.is_valid():
		recording_failure_callback.call(reason)

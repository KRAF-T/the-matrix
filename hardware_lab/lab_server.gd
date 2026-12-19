extends SceneTree

const Sensor = preload("res://hardware_lab/directional_sensor.gd")
const MultiSensor = preload("res://hardware_lab/multizone_sensor.gd")
const ContactSensor = preload("res://hardware_lab/contact_sensor.gd")
const PORT := 29991
var server := TCPServer.new()
var peer: StreamPeerTCP
var input := ""
var world: Node3D
var sensor
var tof
var contact
var contact_readings: Array[Dictionary] = []
var contact_sequence := 0
var tof_readings: Array[Dictionary] = []
var tof_sequence := 0
var elapsed := 0.0
var robot_pose := Transform3D.IDENTITY
var readings: Array[Dictionary] = []
var sequence := 0
var rig_visual: Node3D
var ray_display: MeshInstance3D
var diagnostic_label: Label
var last_range: Dictionary = {}
var last_tof: Dictionary = {}
var last_contact: Dictionary = {}
var capture_path := ""

func _initialize() -> void:
	call_deferred("setup")

func setup() -> void:
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--capture-lab="):
			capture_path = arg.trim_prefix("--capture-lab=")
	world = Node3D.new()
	root.add_child(world)
	# A stone-sized obstacle and a wall behind it. The robot pose starts at the origin.
	add_box(Vector3(0, 0.055, -1.0), Vector3(0.320, 0.110, 0.110))
	add_box(Vector3(0, 0.2, -2.0), Vector3(2.0, 0.4, 0.1))
	sensor = Sensor.new({"id": "front_range", "team": "yellow", "mount": Transform3D(Basis.IDENTITY, Vector3(0, 0.055, 0)), "min_range_m": 0.02, "max_range_m": 3.0, "frequency_hz": 10.0, "latency_s": 0.05})
	tof = MultiSensor.new({"id": "front_tof", "team": "yellow", "mount": Transform3D(Basis.IDENTITY, Vector3(0, 0.055, 0)), "rows": 4, "columns": 4, "min_range_m": 0.02, "max_range_m": 3.0, "frequency_hz": 10.0, "latency_s": 0.05})
	contact = ContactSensor.new({"id": "front_contact", "team": "yellow", "mount": Transform3D(Basis.IDENTITY, Vector3(0, 0.055, -0.25)), "size_m": Vector3(0.02, 0.04, 0.02), "frequency_hz": 20.0, "latency_s": 0.05})
	build_visualization()
	var error := server.listen(PORT, "127.0.0.1")
	if error != OK:
		printerr("LAB_LISTEN_ERROR ", error)
		quit(1)
		return
	print("LAB_READY ", PORT)

func add_box(pos: Vector3, size: Vector3) -> void:
	var body := StaticBody3D.new()
	var collider := CollisionShape3D.new()
	var shape := BoxShape3D.new()
	shape.size = size
	collider.shape = shape
	body.add_child(collider)
	body.position = pos
	world.add_child(body)
	var visible := MeshInstance3D.new()
	var mesh := BoxMesh.new()
	mesh.size = size
	visible.mesh = mesh
	var material := StandardMaterial3D.new()
	material.albedo_color = Color(0.65, 0.48, 0.30) if size.x < 1.0 else Color(0.28, 0.32, 0.39)
	visible.material_override = material
	body.add_child(visible)

func build_visualization() -> void:
	var camera := Camera3D.new()
	world.add_child(camera)
	camera.position = Vector3(2.4, 2.4, 1.8)
	camera.look_at(Vector3(0, 0, -0.8), Vector3.UP)
	camera.current = true
	var light := DirectionalLight3D.new()
	light.rotation_degrees = Vector3(-55, -30, 0)
	world.add_child(light)
	var floor := MeshInstance3D.new()
	var floor_mesh := BoxMesh.new()
	floor_mesh.size = Vector3(2.5, 0.01, 3.2)
	floor.mesh = floor_mesh
	floor.position = Vector3(0, -0.01, -0.8)
	world.add_child(floor)
	rig_visual = Node3D.new()
	world.add_child(rig_visual)
	var rig := MeshInstance3D.new()
	var rig_mesh := BoxMesh.new()
	rig_mesh.size = Vector3(0.28, 0.10, 0.28)
	rig.mesh = rig_mesh
	rig.position.y = 0.05
	var rig_material := StandardMaterial3D.new()
	rig_material.albedo_color = Color(0.92, 0.72, 0.12)
	rig.material_override = rig_material
	rig_visual.add_child(rig)
	ray_display = MeshInstance3D.new()
	world.add_child(ray_display)
	var overlay := CanvasLayer.new()
	root.add_child(overlay)
	diagnostic_label = Label.new()
	diagnostic_label.position = Vector2(16, 16)
	diagnostic_label.add_theme_font_size_override("font_size", 18)
	overlay.add_child(diagnostic_label)

func update_visualization() -> void:
	if rig_visual == null:
		return
	rig_visual.global_transform = robot_pose
	var mesh := ImmediateMesh.new()
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	if last_range.is_empty() and last_tof.is_empty():
		ray_display.mesh = null
		diagnostic_label.text = "Banc expérimental — attente des capteurs"
		return
	mesh.surface_begin(Mesh.PRIMITIVE_LINES, mat)
	var origin := robot_pose * Vector3(0, 0.055, 0)
	if not last_range.is_empty():
		var distance: float = float(last_range.distance_m) if last_range.distance_m != null else 3.0
		mesh.surface_set_color(Color(1.0, 0.3, 0.15))
		mesh.surface_add_vertex(origin)
		mesh.surface_add_vertex(origin - robot_pose.basis.z * distance)
	if not last_tof.is_empty():
		for i in range(tof.sensors.size()):
			var zone = tof.sensors[i]
			var distance: float = float(last_tof.distances_m[i]) if last_tof.distances_m[i] != null else 3.0
			var direction: Vector3 = -(robot_pose.basis * zone.mount.basis).z.normalized()
			mesh.surface_set_color(Color(0.15, 0.8, 1.0) if last_tof.distances_m[i] != null else Color(0.2, 0.3, 0.4))
			mesh.surface_add_vertex(origin)
			mesh.surface_add_vertex(origin + direction * distance)
	mesh.surface_end()
	ray_display.mesh = mesh
	var range_text := "aucune" if last_range.is_empty() or last_range.distance_m == null else "%.3f m" % last_range.distance_m
	var contact_text := "oui" if not last_contact.is_empty() and last_contact.active else "non"
	diagnostic_label.text = "Banc expérimental — rig cinématique\nRouge : distance • Cyan : ToF • Gris : sans retour\nDistance : %s | Contact : %s\nFlèches : déplacer le rig (translation idéale)\nFaisceaux affichés au montage actuel avec mesures retardées" % [range_text, contact_text]

func _physics_process(delta: float) -> bool:
	if world == null or sensor == null:
		return false
	elapsed += delta
	# The graphical rig is deliberately kinematic; it has no collision dynamics.
	var input_motion := Vector3.ZERO
	if Input.is_key_pressed(KEY_UP): input_motion.z -= 1.0
	if Input.is_key_pressed(KEY_DOWN): input_motion.z += 1.0
	if Input.is_key_pressed(KEY_LEFT): input_motion.x -= 1.0
	if Input.is_key_pressed(KEY_RIGHT): input_motion.x += 1.0
	if input_motion.length_squared() > 0.0:
		robot_pose.origin += input_motion.normalized() * 0.15 * delta
	sensor.update(world.get_world_3d().direct_space_state, robot_pose, elapsed)
	tof.update(world.get_world_3d().direct_space_state, robot_pose, elapsed)
	contact.update(world.get_world_3d().direct_space_state, robot_pose, elapsed)
	for sample in contact.poll(elapsed):
		last_contact = sample
		sample["sequence"] = contact_sequence
		contact_sequence += 1
		contact_readings.append(sample)
		if contact_readings.size() > 128:
			contact_readings.pop_front()
	for frame in tof.poll(elapsed):
		last_tof = frame
		frame["sequence"] = tof_sequence
		tof_sequence += 1
		tof_readings.append(frame)
		if tof_readings.size() > 128:
			tof_readings.pop_front()
	for sample in sensor.poll(elapsed):
		last_range = sample
		sample["sequence"] = sequence
		sequence += 1
		readings.append(sample)
		if readings.size() > 128:
			readings.pop_front()
	update_visualization()
	return false

func _process(_delta: float) -> bool:
	if not capture_path.is_empty() and elapsed >= 1.0:
		var path := capture_path
		capture_path = ""
		var image := root.get_texture().get_image()
		var error := image.save_png(path)
		print("LAB_CAPTURE ", path, " status=", error)
		quit(0 if error == OK else 1)
		return false
	if server.is_connection_available() and (peer == null or peer.get_status() != StreamPeerTCP.STATUS_CONNECTED):
		peer = server.take_connection()
		input = ""
	if peer == null:
		return false
	peer.poll()
	if peer.get_status() != StreamPeerTCP.STATUS_CONNECTED:
		peer = null
		return false
	var count := peer.get_available_bytes()
	if count > 0:
		input += peer.get_utf8_string(count)
		while "\n" in input:
			var end := input.find("\n")
			var line := input.substr(0, end)
			input = input.substr(end + 1)
			respond(JSON.parse_string(line))
	return false

func respond(request: Variant) -> void:
	var result := {"ok": true}
	if not request is Dictionary:
		result = {"ok": false, "error": "invalid request"}
	else:
		match str(request.get("action", "")):
			"configuration":
				result["configuration"] = {"team": "yellow", "sensors": [{"id": "front_range", "type": "directional_range", "frame": "sensor", "mount_m": [0, 0.055, 0], "forward_axis": "-Z", "frequency_hz": 10.0, "min_range_m": 0.02, "max_range_m": 3.0, "latency_s": 0.05}, {"id": "front_tof", "type": "multizone_range", "frame": "sensor", "rows": 4, "columns": 4, "horizontal_fov_deg": 45.0, "vertical_fov_deg": 45.0, "frequency_hz": 10.0, "latency_s": 0.05, "min_range_m": 0.02, "max_range_m": 3.0, "mount_m": [0, 0.055, 0], "forward_axis": "-Z"}, {"id": "front_contact", "type": "binary_contact", "frame": "sensor", "mount_m": [0, 0.055, -0.25], "size_m": [0.02, 0.04, 0.02], "frequency_hz": 20.0, "latency_s": 0.05}]}
			"samples":
				result["samples"] = readings.duplicate(true)
				readings.clear()
			"tof_samples":
				result["samples"] = tof_readings.duplicate(true)
				tof_readings.clear()
			"contact_samples":
				result["samples"] = contact_readings.duplicate(true)
				contact_readings.clear()
			"reset":
				# Restore the initial robot pose without resetting the monotonic clock.
				robot_pose = Transform3D.IDENTITY
				readings.clear()
				tof_readings.clear()
				sensor.reset(elapsed)
				tof.reset(elapsed)
				contact_readings.clear()
				contact.reset(elapsed)
				last_range = {}
				last_tof = {}
				last_contact = {}
			"advance":
				var distance: Variant = request.get("distance_m")
				if not (distance is float or distance is int) or not is_finite(float(distance)) or absf(float(distance)) > 0.1:
					result = {"ok": false, "error": "distance_m must be finite and within ±0.1 m"}
				else:
					robot_pose.origin += -robot_pose.basis.z * float(distance)
			_:
				result = {"ok": false, "error": "unknown action"}
	peer.put_data((JSON.stringify(result) + "\n").to_utf8_buffer())

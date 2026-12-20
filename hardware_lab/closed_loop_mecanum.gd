extends SceneTree
## Closed-loop probe using a rendered white face marker in a SubViewport.
## Uses the existing Mecanum drivetrain, wheel odometry and IMU models.
const Directional = preload("res://hardware_lab/directional_sensor.gd")
const MultiSensor = preload("res://hardware_lab/multizone_sensor.gd")
const Imu = preload("res://imu.gd")
const Drive = preload("res://drivetrain.gd")
const Mecanum = preload("res://mecanum.gd")
const RADIUS := 0.042
const LEVER := 0.1215 + 0.092
var probe_profile := "nominal"
const DT := 1.0 / 60.0
const CAMERA_HEIGHT := 0.226
const MARKER_HEIGHT := 0.055
const TARGET_OFFSET := 0.25
const SENSOR_OFFSET := 0.10
const STONE_HALF_DEPTH := 0.055
var world: Node3D
var viewport: SubViewport
var camera_node: Camera3D

func _initialize() -> void:
	call_deferred("run")

func camera_observation() -> Variant:
	# White marker pixels only. Sampling every second pixel avoids object pose access.
	var frame := viewport.get_texture().get_image()
	var min_x := frame.get_width()
	var max_x := -1
	var min_y := frame.get_height()
	var max_y := -1
	for y in range(0, frame.get_height(), 2):
		for x in range(0, frame.get_width(), 2):
			var pixel := frame.get_pixel(x, y)
			if pixel.r > 0.9 and pixel.g > 0.9 and pixel.b > 0.9:
				min_x = mini(min_x, x)
				max_x = maxi(max_x, x)
				min_y = mini(min_y, y)
				max_y = maxi(max_y, y)
	if max_x < min_x or max_y <= min_y:
		return null
	var cx := 0.5 * (min_x + max_x + 1)
	var cy := 0.5 * (min_y + max_y + 1)
	var ny := 1.0 - 2.0 * cy / frame.get_height()
	var tangent := ny * tan(deg_to_rad(30.0))
	if tangent >= -0.01:
		return null
	var nx := 2.0 * cx / frame.get_width() - 1.0
	var aspect := float(frame.get_width()) / frame.get_height()
	return {"range_m": (CAMERA_HEIGHT - MARKER_HEIGHT) / -tangent,
		"bearing_rad": atan(nx * aspect * tan(deg_to_rad(30.0)))}

func decision(mode: String, camera_range: Variant, range_m: Variant, depth: Variant,
		odom_estimate: Variant) -> Dictionary:
	# Inputs are observations/estimates only; never the scene state or target pose.
	var clearance: Variant = null
	if camera_range != null:
		clearance = float(camera_range) - (TARGET_OFFSET - STONE_HALF_DEPTH)
	elif mode == "camera_odom" and odom_estimate != null:
		clearance = float(odom_estimate) - (TARGET_OFFSET - STONE_HALF_DEPTH)
	elif mode == "camera_range" and range_m != null:
		clearance = float(range_m) - (TARGET_OFFSET - SENSOR_OFFSET - STONE_HALF_DEPTH)
	elif mode == "camera_tof" and depth != null:
		clearance = float(depth) - (TARGET_OFFSET - SENSOR_OFFSET - STONE_HALF_DEPTH)
	if clearance == null:
		return {"speed": 0.0, "reason": "no_observation"}
	if float(clearance) <= 0.003:
		return {"speed": 0.0, "reason": "target"}
	return {"speed": minf(0.10, maxf(0.015, float(clearance) * 0.7)), "reason": "approach"}

func trial(mode: String, seed_value: int) -> Dictionary:
	world = Node3D.new()
	root.add_child(world)
	var target := StaticBody3D.new()
	target.collision_layer = 1
	var shape := BoxShape3D.new()
	shape.size = Vector3(0.320, 0.109, 0.110)
	var collider := CollisionShape3D.new()
	collider.shape = shape
	target.add_child(collider)
	var target_mesh := MeshInstance3D.new()
	var mesh := BoxMesh.new()
	mesh.size = shape.size
	target_mesh.mesh = mesh
	var cardboard := StandardMaterial3D.new()
	cardboard.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	cardboard.albedo_color = Color(0.35, 0.22, 0.12)
	target_mesh.material_override = cardboard
	target.add_child(target_mesh)
	target.position = Vector3(0, 0.055, -0.90)
	world.add_child(target)
	# A thin visible face marker, separate from the opaque stone collider.
	# The controller sees only binary marker pixels; nearer layer-1 bodies occlude it.
	var marker := StaticBody3D.new()
	marker.collision_layer = 2
	marker.position = Vector3(0, 0.055, -0.844)
	var marker_shape := BoxShape3D.new()
	marker_shape.size = Vector3(0.08, 0.08, 0.002)
	var marker_collider := CollisionShape3D.new()
	marker_collider.shape = marker_shape
	marker.add_child(marker_collider)
	var marker_mesh := MeshInstance3D.new()
	var quad := QuadMesh.new()
	quad.size = Vector2(0.08, 0.08)
	marker_mesh.mesh = quad
	var white := StandardMaterial3D.new()
	white.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	white.albedo_color = Color.WHITE
	marker_mesh.material_override = white
	marker.add_child(marker_mesh)
	world.add_child(marker)
	var chassis := CharacterBody3D.new()
	chassis.collision_mask = 1
	var chassis_shape := BoxShape3D.new()
	chassis_shape.size = Vector3(0.28, 0.10, 0.30)
	var chassis_collider := CollisionShape3D.new()
	chassis_collider.shape = chassis_shape
	chassis_collider.position.y = 0.055
	chassis.add_child(chassis_collider)
	world.add_child(chassis)
	viewport = SubViewport.new()
	viewport.size = Vector2i(160, 120)
	viewport.render_target_update_mode = SubViewport.UPDATE_ALWAYS
	root.add_child(viewport)
	viewport.world_3d = world.get_world_3d()
	camera_node = Camera3D.new()
	camera_node.fov = 60.0
	camera_node.near = 0.01
	viewport.add_child(camera_node)
	camera_node.current = true
	await physics_frame
	await physics_frame
	var mount := Transform3D(Basis.IDENTITY, Vector3(0, 0.055, -SENSOR_OFFSET))
	var laser = Directional.new({"mount": mount, "min_range_m": 0.02, "max_range_m": 2.0,
		"frequency_hz": 10.0, "latency_s": 0.05, "noise_stddev_m": 0.001, "seed": seed_value})
	var tof = MultiSensor.new({"mount": mount, "rows": 4, "columns": 4, "min_range_m": 0.02,
		"max_range_m": 2.0, "frequency_hz": 10.0, "latency_s": 0.05,
		"noise_stddev_m": 0.001, "seed": seed_value})
	# The simulated object's layer is observable by the camera proxy and the ranges.
	laser.collision_mask = 3
	for zone in tof.sensors:
		zone.collision_mask = 3
	var rng := RandomNumberGenerator.new()
	rng.seed = seed_value
	var slip := rng.randf_range(-0.02, 0.02)
	var profiles: Dictionary = JSON.parse_string(FileAccess.get_file_as_string("res://dynamics_profiles.json"))
	var dynamics: Dictionary = profiles[probe_profile].duplicate(true)
	dynamics.drivetrain.longitudinal_slip = clampf(float(dynamics.drivetrain.longitudinal_slip) + slip, 0.0, 0.95)
	var drive = Drive.new()
	drive.configure(dynamics.drivetrain)
	var actual_yaw := rng.randf_range(-0.035, 0.035)
	chassis.basis = Basis(Vector3.UP, actual_yaw)
	var pose := chassis.global_transform
	var excluded: Array[RID] = [chassis.get_rid()]
	var blocked_ticks := 0
	var stalled_ticks := 0
	var imu = Imu.new()
	imu.configure(Vector3.ZERO, Vector3.ZERO)
	imu.configure_effects(dynamics.imu, seed_value + 900)
	imu.reset(pose)
	var predicted_bearing: Variant = null
	var angular_velocity := 0.0
	var encoder_angles := [0.0, 0.0, 0.0, 0.0]
	var encoder_last := [0, 0, 0, 0]
	var encoder_pending: Array[Dictionary] = []
	var encoder_rng := RandomNumberGenerator.new()
	encoder_rng.seed = seed_value + 1900
	var encoder_config: Dictionary = dynamics.encoder
	var odom: Variant = null
	var last_range: Variant = null
	var last_depth: Variant = null
	var last_range_t := -100.0
	var last_depth_t := -100.0
	var blind_since := -1.0
	var first_blind := -1.0
	var first_blind_distance := -1.0
	var last_visible_range := -1.0
	var result_reason := "timeout"
	var ticks := 0
	var velocity := 0.0
	for tick in range(600):
		await physics_frame
		if tick % 120 == 0: print("RENDERED_PROGRESS ", mode, " seed=", seed_value, " tick=", tick)
		var time := tick * DT
		var wheels: PackedFloat32Array = Mecanum.wheel_speeds(velocity, 0.0, angular_velocity, RADIUS, LEVER, 0.35)
		var effective: Vector3 = drive.advance(wheels, DT, RADIUS, LEVER)
		actual_yaw += effective.z * DT
		chassis.basis = Basis(Vector3.UP, actual_yaw)
		var before_move := chassis.global_position
		var requested := (chassis.global_basis.x * effective.x - chassis.global_basis.z * effective.y) * DT
		var collision := chassis.move_and_collide(requested)
		if collision != null:
			blocked_ticks += 1
		var actual_distance := chassis.global_position.distance_to(before_move)
		var obstructed := requested.length() > 0.00001 and actual_distance < requested.length() * 0.1
		if obstructed:
			stalled_ticks += 1
		drive.resolve_obstruction(obstructed, DT)
		pose = chassis.global_transform
		var imu_sample: Dictionary = imu.advance(pose, DT)
		if predicted_bearing != null:
			predicted_bearing = float(predicted_bearing) + float(imu_sample.angular_velocity_rad_s.z) * DT
		# Four wheel encoder counts, sampled at the simulation tick rate, with
		# configured calibration, noise, drops and delayed delivery.
		var encoder_counts := []
		var scales: Array = encoder_config.get("calibration_scale", [1.0, 1.0, 1.0, 1.0])
		for i in range(4):
			encoder_angles[i] += drive.actual[i] * DT
			var count: float = encoder_angles[i] * 1024.0 / TAU * float(scales[i])
			count += encoder_rng.randfn(0.0, float(encoder_config.get("noise_ticks", 0.0)))
			encoder_counts.append(roundi(count))
		if encoder_rng.randf() >= float(encoder_config.get("drop_probability", 0.0)):
			encoder_pending.append({"available": time + float(encoder_config.get("latency_s", 0.0)), "counts": encoder_counts})
		while not encoder_pending.is_empty() and float(encoder_pending[0].available) <= time + 0.0000001:
			var delivered: Dictionary = encoder_pending.pop_front()
			var wheel_delta := PackedFloat32Array()
			for i in range(4):
				wheel_delta.append((int(delivered.counts[i]) - encoder_last[i]) * TAU / 1024.0)
				encoder_last[i] = int(delivered.counts[i])
			if odom != null:
				var estimated_motion: Vector3 = Mecanum.body_velocity(wheel_delta, RADIUS, LEVER)
				odom = float(odom) - estimated_motion.y
		camera_node.global_transform = pose * Transform3D(Basis.IDENTITY, Vector3(0, CAMERA_HEIGHT, 0))
		await RenderingServer.frame_post_draw
		var observation: Variant = camera_observation()
		var camera: Variant = null
		if observation != null:
			camera = observation.range_m
			predicted_bearing = observation.bearing_rad
			last_visible_range = camera
			odom = camera
			blind_since = -1.0
		else:
			if blind_since < 0: blind_since = time
			if first_blind < 0:
				first_blind = time
				first_blind_distance = pose.origin.distance_to(target.global_position - Vector3(0, 0.055, 0))
		laser.update(world.get_world_3d().direct_space_state, pose, time, excluded)
		tof.update(world.get_world_3d().direct_space_state, pose, time, excluded)
		for sample in laser.poll(time):
			last_range = sample.distance_m if sample.status == "valid" else null
			last_range_t = sample.timestamp_s
		for frame in tof.poll(time):
			last_depth = null
			for i in [5, 6, 9, 10]:
				if frame.distances_m[i] != null:
					var projected: float = float(frame.distances_m[i]) * tof.sensors[i].mount.basis.z.z
					if last_depth == null or projected < float(last_depth): last_depth = projected
			last_depth_t = frame.timestamp_s
		if time - last_range_t > 0.3: last_range = null
		if time - last_depth_t > 0.3: last_depth = null
		var command := decision(mode, camera, last_range, last_depth, odom)
		velocity = command.speed
		if observation != null:
			angular_velocity = clampf(-2.0 * float(observation.bearing_rad), -0.4, 0.4)
		elif mode == "camera_odom" and predicted_bearing != null:
			angular_velocity = clampf(-2.0 * float(predicted_bearing), -0.4, 0.4)
		else:
			angular_velocity = 0.0
		ticks = tick + 1
		if command.reason == "target":
			result_reason = "target"
			break
		if command.reason == "no_observation" and blind_since >= 0 and time - blind_since > 0.5:
			result_reason = "blind_stop"
			break
	# Evaluation only: query a 3 mm shell around the chassis after the trial.
	# This is not a contact sensor and never influences the controller.
	var shell := BoxShape3D.new()
	shell.size = chassis_shape.size + Vector3(0.006, 0, 0.006)
	var near_query := PhysicsShapeQueryParameters3D.new()
	near_query.shape = shell
	near_query.transform = chassis.global_transform * Transform3D(Basis.IDENTITY, Vector3(0, 0.055, 0))
	near_query.collision_mask = 1
	near_query.exclude = excluded
	var near_static := not world.get_world_3d().direct_space_state.intersect_shape(near_query, 1).is_empty()
	# Evaluation only: target pose is never passed to decision().
	var true_center_distance := pose.origin.distance_to(target.global_position - Vector3(0, 0.055, 0))
	var error := true_center_distance - TARGET_OFFSET
	var result := {"mode": mode, "seed": seed_value, "slip_variation": slip, "dynamics_profile": probe_profile,
		"time_s": ticks * DT, "reason": result_reason, "first_blind_s": first_blind,
		"first_blind_distance_m": first_blind_distance, "last_camera_estimate_m": last_visible_range,
		"final_error_m": error, "lateral_error_m": pose.origin.x, "final_yaw_rad": actual_yaw, "collision_ticks": blocked_ticks, "motion_stalled_ticks": stalled_ticks, "within_3mm_of_obstacle": near_static, "within_10mm": absf(error) <= 0.010}
	viewport.queue_free()
	world.queue_free()
	await process_frame
	return result

func run() -> void:
	var rows := []
	var seeds := [1, 2, 3, 4, 5]
	var modes := ["camera", "camera_odom", "camera_range", "camera_tof"]
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--probe-dynamics="):
			probe_profile = arg.trim_prefix("--probe-dynamics=")
			assert(probe_profile in ["nominal", "stress"])
		if arg.begins_with("--probe-seed="):
			seeds = [int(arg.trim_prefix("--probe-seed="))]
		if arg.begins_with("--probe-mode="):
			modes = [arg.trim_prefix("--probe-mode=")]
	for seed_value in seeds:
		for mode in modes:
			rows.append(await trial(mode, seed_value))
	print("CLOSED_LOOP_MECANUM ", JSON.stringify({"dt_s": DT, "camera": "rendered 160x120 white marker; Mecanum wheel/IMU model; physical translating chassis", "results": rows}))
	quit()

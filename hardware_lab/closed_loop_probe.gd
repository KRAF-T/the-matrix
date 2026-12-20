extends SceneTree
## Short, deterministic closed-loop sensor probe. Camera is a geometric silhouette,
## not rendered pixels; odometry is a simple noisy distance increment, no yaw.
const Directional = preload("res://hardware_lab/directional_sensor.gd")
const MultiSensor = preload("res://hardware_lab/multizone_sensor.gd")
const DT := 1.0 / 60.0
const CAMERA_HEIGHT := 0.226
const MARKER_HEIGHT := 0.055
const TARGET_OFFSET := 0.25
const SENSOR_OFFSET := 0.10
const STONE_HALF_DEPTH := 0.055
var world: Node3D

func _initialize() -> void:
	call_deferred("run")

func camera_observation(space: PhysicsDirectSpaceState3D, pose: Transform3D) -> Variant:
	# Each ray is one binary image pixel in a vertical stripe. The marker is a
	# collision layer proxy, and the first intersection determines occlusion.
	# No depth, collider position, or identifier is returned to the controller.
	var visible: Array[float] = []
	var origin := pose * Vector3(0, CAMERA_HEIGHT, 0)
	for i in range(61):
		var angle := deg_to_rad(-30.0 + float(i))
		var direction := pose.basis * Vector3(0, sin(angle), -cos(angle))
		var q := PhysicsRayQueryParameters3D.create(origin, origin + direction * 3.0, 3)
		var hit := space.intersect_ray(q)
		if not hit.is_empty() and (hit.collider.collision_layer & 2) != 0:
			visible.append(angle)
	if visible.is_empty():
		return null
	var center_angle := (visible[0] + visible[-1]) * 0.5
	if center_angle >= -0.01:
		return null
	# Known marker height and calibrated mounting; estimate optical-axis distance.
	return (CAMERA_HEIGHT - MARKER_HEIGHT) / tan(-center_angle)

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
	world.add_child(marker)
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
	var slip := rng.randf_range(-0.08, 0.08)
	var pose := Transform3D.IDENTITY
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
		var time := tick * DT
		pose.origin.z -= velocity * DT * (1.0 + slip)
		if odom != null:
			odom = float(odom) - velocity * DT
		var camera: Variant = camera_observation(world.get_world_3d().direct_space_state, pose)
		if camera != null:
			last_visible_range = camera
			odom = camera
			blind_since = -1.0
		else:
			if blind_since < 0: blind_since = time
			if first_blind < 0:
				first_blind = time
				first_blind_distance = pose.origin.distance_to(target.global_position - Vector3(0, 0.055, 0))
		laser.update(world.get_world_3d().direct_space_state, pose, time)
		tof.update(world.get_world_3d().direct_space_state, pose, time)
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
		ticks = tick + 1
		if command.reason == "target":
			result_reason = "target"
			break
		if command.reason == "no_observation" and blind_since >= 0 and time - blind_since > 0.5:
			result_reason = "blind_stop"
			break
	# Evaluation only: target pose is never passed to decision().
	var true_center_distance := pose.origin.distance_to(target.global_position - Vector3(0, 0.055, 0))
	var error := true_center_distance - TARGET_OFFSET
	var result := {"mode": mode, "seed": seed_value, "slip_fraction": slip,
		"time_s": ticks * DT, "reason": result_reason, "first_blind_s": first_blind,
		"first_blind_distance_m": first_blind_distance, "last_camera_estimate_m": last_visible_range,
		"final_error_m": error, "within_10mm": absf(error) <= 0.010}
	world.queue_free()
	await process_frame
	return result

func run() -> void:
	var rows := []
	for seed_value in [1, 2, 3, 4, 5]:
		for mode in ["camera", "camera_odom", "camera_range", "camera_tof"]:
			rows.append(await trial(mode, seed_value))
	print("CLOSED_LOOP_PROBE ", JSON.stringify({"dt_s": DT, "camera": "binary collision-ray silhouette, not rendered images", "results": rows}))
	quit()

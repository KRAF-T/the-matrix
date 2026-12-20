extends SceneTree
## Compare a low physical ray with the existing rotating LiDAR proxy at one bearing.
const Directional = preload("res://hardware_lab/directional_sensor.gd")
const Lidar = preload("res://lidar.gd")

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var world := Node3D.new()
	root.add_child(world)
	var body := StaticBody3D.new()
	var collider := CollisionShape3D.new()
	var shape := BoxShape3D.new()
	shape.size = Vector3(0.10, 0.15, 0.10)
	collider.shape = shape
	body.add_child(collider)
	body.position = Vector3(0, 0.075, -1.0)
	world.add_child(body)
	# The production rotating LiDAR uses explicit box proxies rather than physics rays.
	var proxy := Node3D.new()
	proxy.position = body.position
	proxy.set_meta("lidar_size", shape.size)
	world.add_child(proxy)
	await physics_frame
	await physics_frame
	var lower = Directional.new({"mount": Transform3D(Basis.IDENTITY, Vector3(0, 0.075, 0)),
		"min_range_m": 0.02, "max_range_m": 3.0})
	lower.update(world.get_world_3d().direct_space_state, Transform3D.IDENTITY, 0.0)
	var sample: Dictionary = lower.poll(0.0)[0]
	var obstacles: Array[Node3D] = [proxy]
	var rotating := Lidar.cast_ray(Transform3D.IDENTITY, obstacles, 0.0, 0.390)
	assert(sample.status == "valid" and absf(float(sample.distance_m) - 0.95) < 0.002)
	assert(rotating == 0.0)
	print("LOW_OBSTACLE_PROBE ", JSON.stringify({"obstacle_height_m": 0.15,
		"low_mount_height_m": 0.075, "low_status": sample.status,
		"low_distance_m": sample.distance_m, "rotating_mount_height_m": 0.39,
		"rotating_return_m": rotating, "rotating_model": "existing_box_proxy_one_bearing"}))
	quit()

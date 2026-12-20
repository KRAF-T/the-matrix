extends SceneTree

const Sensor = preload("res://hardware_lab/directional_sensor.gd")

func _initialize() -> void:
	call_deferred("run")

func make_box(z: float) -> StaticBody3D:
	var body := StaticBody3D.new()
	var shape := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = Vector3(1, 1, 0.2)
	shape.shape = box
	body.add_child(shape)
	body.position.z = z
	return body

func run() -> void:
	var scene := Node3D.new()
	root.add_child(scene)
	var near := make_box(-1.0)
	var far := make_box(-2.0)
	scene.add_child(near)
	scene.add_child(far)
	await physics_frame
	await physics_frame
	var sensor = Sensor.new({"frequency_hz": 10.0, "latency_s": 0.05, "min_range_m": 0.2})
	var space := scene.get_world_3d().direct_space_state
	sensor.update(space, Transform3D.IDENTITY, 0.0)
	assert(sensor.poll(0.04).is_empty())
	var first: Array[Dictionary] = sensor.poll(0.05)
	assert(first.size() == 1 and first[0].status == "valid")
	assert(absf(first[0].distance_m - 0.9) < 0.001)
	sensor.update(space, Transform3D.IDENTITY, 0.05)
	assert(sensor.poll(1.0).is_empty())
	sensor.update(space, Transform3D.IDENTITY, 0.1, [near.get_rid()])
	var second: Array[Dictionary] = sensor.poll(0.15)
	assert(second.size() == 1 and absf(second[0].distance_m - 1.9) < 0.001)
	sensor.update(space, Transform3D.IDENTITY, 0.2, [near.get_rid(), far.get_rid()])
	var miss: Array[Dictionary] = sensor.poll(0.25)
	assert(miss.size() == 1 and miss[0].status == "no_return" and miss[0].distance_m == null)
	var close_sensor = Sensor.new({"min_range_m": 1.0})
	close_sensor.update(space, Transform3D.IDENTITY, 0.0)
	var close: Array[Dictionary] = close_sensor.poll(0.0)
	assert(close.size() == 1 and close[0].status == "below_min_range")
	sensor.update(space, Transform3D.IDENTITY, 0.3)
	sensor.reset(0.31)
	assert(sensor.poll(1.0).is_empty())
	sensor.update(space, Transform3D.IDENTITY, 0.31)
	assert(sensor.poll(0.36).size() == 1)
	print("PASS directional sensor: occlusion, exclusion, latency, cadence, miss, minimum range")
	quit()

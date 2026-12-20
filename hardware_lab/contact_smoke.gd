extends SceneTree
const Sensor = preload("res://hardware_lab/contact_sensor.gd")

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var world := Node3D.new()
	root.add_child(world)
	var body := StaticBody3D.new()
	var shape := BoxShape3D.new()
	shape.size = Vector3(0.1, 0.1, 0.1)
	var collider := CollisionShape3D.new()
	collider.shape = shape
	body.add_child(collider)
	body.position.z = -1
	world.add_child(body)
	await physics_frame
	await physics_frame
	var sensor = Sensor.new({"latency_s": 0.1})
	var space := world.get_world_3d().direct_space_state
	sensor.update(space, Transform3D.IDENTITY, 0.0)
	assert(sensor.poll(0.05).is_empty())
	assert(not sensor.poll(0.1)[0].active)
	var touching := Transform3D(Basis.IDENTITY, Vector3(0, 0, -0.95))
	sensor.update(space, touching, 0.1)
	assert(sensor.poll(0.2)[0].active)
	sensor.update(space, touching, 0.2, [body.get_rid()])
	assert(not sensor.poll(0.3)[0].active)
	print("PASS contact: overlap, latency, exclusion")
	quit()

extends SceneTree
## Exploratory physics probe, not the existing gripper or a full robot.
var world: Node3D

func _initialize() -> void:
	call_deferred("run")

func box_body(y: float, friction: float) -> RigidBody3D:
	var body := RigidBody3D.new()
	var material := PhysicsMaterial.new()
	material.friction = friction
	body.physics_material_override = material
	body.mass = 0.1
	body.can_sleep = false
	var shape := BoxShape3D.new()
	shape.size = Vector3(0.320, 0.109, 0.110)
	var collision := CollisionShape3D.new()
	collision.shape = shape
	body.add_child(collision)
	body.position.y = y
	return body

func trial(friction: float, acceleration: float) -> Dictionary:
	world = Node3D.new()
	root.add_child(world)
	var bottom := box_body(0.3, friction)
	bottom.freeze_mode = RigidBody3D.FREEZE_MODE_KINEMATIC
	bottom.freeze = true
	var top := box_body(0.410, friction)
	world.add_child(bottom)
	world.add_child(top)
	# Settle without a floor: the bottom is held by the support and the top is free.
	for i in range(45):
		await physics_frame
	var start_top := top.global_position
	var t := 0.0
	var dt := 1.0 / float(Engine.physics_ticks_per_second)
	for i in range(90):
		await physics_frame
		t += dt
		# Acceleration for 0.5 s, then constant velocity. Max distance is bounded.
		var ramp := minf(t, 0.5)
		bottom.position.x = 0.5 * acceleration * ramp * ramp + acceleration * 0.5 * maxf(0.0, t - 0.5)
	var displacement := top.global_position.x - start_top.x
	var slip := top.global_position.x - bottom.global_position.x
	var height := top.global_position.y
	var result := {"friction": friction, "acceleration_m_s2": acceleration,
		"bottom_displacement_m": bottom.position.x, "top_displacement_m": displacement,
		"relative_x_m": slip, "top_height_m": height,
		"fell": height < bottom.position.y - 0.05}
	world.queue_free()
	await process_frame
	return result

func run() -> void:
	var results: Array = []
	for friction in [0.3, 0.6]:
		for acceleration in [0.5, 2.0]:
			results.append(await trial(friction, acceleration))
	print("STACK_PROBE ", JSON.stringify({"physics_ticks_per_second": Engine.physics_ticks_per_second,
		"stone_mass_kg": 0.1, "duration_s": 1.5, "results": results}))
	quit()

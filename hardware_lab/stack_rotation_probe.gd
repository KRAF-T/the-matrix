extends SceneTree
## A free top stone on a kinematic bottom stone; this does not model a robot.
var world: Node3D

func _initialize() -> void:
	call_deferred("run")

func stone(y: float, friction: float) -> RigidBody3D:
	var body := RigidBody3D.new()
	var surface := PhysicsMaterial.new()
	surface.friction = friction
	body.physics_material_override = surface
	body.mass = 0.1
	body.can_sleep = false
	var shape := BoxShape3D.new()
	shape.size = Vector3(0.320, 0.109, 0.110)
	var collider := CollisionShape3D.new()
	collider.shape = shape
	body.add_child(collider)
	body.position.y = y
	return body

func trial(friction: float, speed: float) -> Dictionary:
	world = Node3D.new()
	root.add_child(world)
	var lower := stone(0.3, friction)
	lower.freeze_mode = RigidBody3D.FREEZE_MODE_KINEMATIC
	lower.freeze = true
	var upper := stone(0.410, friction)
	upper.position.x = 0.025
	world.add_child(lower)
	world.add_child(upper)
	for i in range(45):
		await physics_frame
	var initial := lower.to_local(upper.global_position)
	var max_slip := 0.0
	var min_height := upper.global_position.y
	var dt := 1.0 / float(Engine.physics_ticks_per_second)
	for i in range(90):
		await physics_frame
		# Ramp angular speed linearly to its setpoint over 0.5 s.
		var t := (i + 1) * dt
		var ramp := minf(t, 0.5)
		lower.rotation.y = speed * (ramp * ramp + maxf(0.0, t - 0.5))
		var local := lower.to_local(upper.global_position)
		max_slip = maxf(max_slip, Vector2(local.x - initial.x, local.z - initial.z).length())
		min_height = minf(min_height, upper.global_position.y)
	var end := lower.to_local(upper.global_position)
	var result := {"friction": friction, "angular_speed_rad_s": speed,
		"initial_offset_x_m": initial.x, "final_offset_x_m": end.x,
		"final_offset_z_m": end.z, "max_relative_translation_m": max_slip,
		"min_height_m": min_height, "fell": min_height < lower.position.y - 0.05}
	world.queue_free()
	await process_frame
	return result

func run() -> void:
	var results: Array = []
	for friction in [0.3, 0.6]:
		for speed in [0.0, 0.6, 1.2]:
			results.append(await trial(friction, speed))
	print("STACK_ROTATION_PROBE ", JSON.stringify({"physics_ticks_per_second": Engine.physics_ticks_per_second,
		"stone_mass_kg": 0.1, "duration_s": 1.5, "results": results}))
	quit()

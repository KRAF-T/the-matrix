extends SceneTree
## Experimental passive centering test: a free stone drops through fixed guides.
## This is a separate mechanism proof of concept, not the current gripper.
const Gripper = preload("res://gripper.gd")
var world: Node3D

func _initialize() -> void:
	call_deferred("run")

func static_box(pos: Vector3, size: Vector3, angle: float = 0.0) -> void:
	var body := StaticBody3D.new()
	var shape := BoxShape3D.new()
	shape.size = size
	var collider := CollisionShape3D.new()
	collider.shape = shape
	body.add_child(collider)
	body.position = pos
	body.rotation.z = angle
	world.add_child(body)

func trial(offset: float, guided: bool) -> Dictionary:
	world = Node3D.new()
	root.add_child(world)
	static_box(Vector3(0, -0.02, 0), Vector3(1.0, 0.04, 0.5))
	if guided:
		# Vertical aperture at floor is about 0.33 m; it opens upward.
		static_box(Vector3(-0.207, 0.14, 0), Vector3(0.01, 0.22, 0.16), 0.36)
		static_box(Vector3(0.207, 0.14, 0), Vector3(0.01, 0.22, 0.16), -0.36)
	var stone := RigidBody3D.new()
	stone.mass = 0.1
	stone.can_sleep = false
	var material := PhysicsMaterial.new()
	material.friction = 0.3
	stone.physics_material_override = material
	var shape := BoxShape3D.new()
	shape.size = Vector3(0.320, 0.109, 0.110)
	var collision := CollisionShape3D.new()
	collision.shape = shape
	stone.add_child(collision)
	stone.position = Vector3(offset, 0.34, 0)
	world.add_child(stone)
	for i in range(150):
		await physics_frame
	var settled_speed := stone.linear_velocity.length()
	# Exercise the existing selection routine after settling. The jaws are not
	# physically closed here: this measures eligibility, not a complete grasp.
	var robot := CharacterBody3D.new()
	robot.position = Vector3(0, 0, 0.250)
	world.add_child(robot)
	var gripper = Gripper.new()
	robot.add_child(gripper)
	var candidates: Array[RigidBody3D] = [stone]
	gripper.setup(robot, candidates)
	gripper.try_grasp()
	var eligible := is_instance_valid(gripper.held)
	var result := {"eligible_for_existing_gripper": eligible, "variant": "inclined_guides" if guided else "no_guides", "initial_offset_m": offset,
		"final_offset_m": stone.position.x, "height_m": stone.position.y,
		"rotation_rad": [stone.rotation.x, stone.rotation.y, stone.rotation.z],
		"speed_m_s": settled_speed}
	world.queue_free()
	await process_frame
	return result

func run() -> void:
	var results: Array = []
	for offset in [-0.03, -0.015, 0.0, 0.015, 0.03]:
		for guided in [false, true]:
			results.append(await trial(offset, guided))
	print("FUNNEL_PROBE ", JSON.stringify({"physics_ticks_per_second": Engine.physics_ticks_per_second,
		"stone_mass_kg": 0.1, "duration_s": 2.5, "results": results}))
	quit()

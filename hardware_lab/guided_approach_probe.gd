extends SceneTree
## Compare original and guided grippers during a slow physical approach.
const Gripper = preload("res://gripper.gd")
const Guided = preload("res://hardware_lab/guided_gripper.gd")
const Arena = preload("res://arena.gd")
var world: Node3D

func _initialize() -> void:
	call_deferred("run")

func trial(offset: float, guided: bool) -> Dictionary:
	world = Node3D.new()
	root.add_child(world)
	var floor := StaticBody3D.new()
	var floor_shape := BoxShape3D.new()
	floor_shape.size = Vector3(2, 0.04, 2)
	var floor_collision := CollisionShape3D.new()
	floor_collision.shape = floor_shape
	floor.add_child(floor_collision)
	floor.position.y = -0.02
	world.add_child(floor)
	var robot := CharacterBody3D.new()
	robot.collision_mask = 3
	world.add_child(robot)
	var stone := RigidBody3D.new()
	stone.mass = 0.09
	stone.can_sleep = false
	var shape := BoxShape3D.new()
	shape.size = Vector3(0.320, 0.109, 0.110)
	var stone_collision := CollisionShape3D.new()
	stone_collision.shape = shape
	stone.add_child(stone_collision)
	stone.position = Vector3(offset, 0.055, -0.5)
	world.add_child(stone)
	var gripper = Guided.new() if guided else Gripper.new()
	robot.add_child(gripper)
	var candidates: Array[RigidBody3D] = [stone]
	gripper.setup(robot, candidates)
	var arena := Arena.new()
	for i in range(30):
		await physics_frame
	var dt := 1.0 / float(Engine.physics_ticks_per_second)
	# Reuse the production collision and pushing routine, with no autonomous control.
	for i in range(150):
		await physics_frame
		arena.move_robot_body(robot, gripper, null, Vector3(0, 0.1, 0), dt)
		gripper.advance(dt)
	var relative := robot.to_local(stone.global_position)
	gripper.try_grasp()
	var result := {"variant": "guided" if guided else "reference", "initial_offset_m": offset,
		"robot_travel_m": -robot.position.z, "final_relative_m": [relative.x, relative.y, relative.z],
		"selected_by_gripper": is_instance_valid(gripper.held), "status": gripper.status}
	arena.free()
	world.queue_free()
	await process_frame
	return result

func run() -> void:
	var results: Array = []
	for offset in [-0.01, 0.0, 0.01]:
		for guided in [false, true]:
			results.append(await trial(offset, guided))
	print("GUIDED_APPROACH ", JSON.stringify({"physics_ticks_per_second": Engine.physics_ticks_per_second,
		"approach_speed_m_s": 0.1, "duration_s": 2.5, "results": results}))
	quit()

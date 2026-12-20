extends SceneTree
## Exercises the existing try_grasp routine directly, not the full jaw-closing cycle.
const Gripper = preload("res://gripper.gd")

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var world := Node3D.new()
	root.add_child(world)
	var robot := CharacterBody3D.new()
	world.add_child(robot)
	var stone := RigidBody3D.new()
	stone.gravity_scale = 0.0
	world.add_child(stone)
	var gripper = Gripper.new()
	robot.add_child(gripper)
	var stones: Array[RigidBody3D] = [stone]
	gripper.setup(robot, stones)
	await physics_frame
	var results: Array = []
	for offset in [-0.010, -0.004, -0.002, 0.0, 0.002, 0.004, 0.010]:
		gripper.open()
		stone.global_position = Vector3(offset, 0.055, -0.250)
		stone.global_rotation = Vector3.ZERO
		gripper.try_grasp()
		results.append({"offset_m": offset, "held": is_instance_valid(gripper.held), "status": gripper.status})
	print("GRIPPER_PROBE ", JSON.stringify({"method": "direct_try_grasp", "results": results}))
	quit()

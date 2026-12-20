extends SceneTree
const StackGripper = preload("res://hardware_lab/stack_gripper.gd")

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var world := Node3D.new()
	root.add_child(world)
	var robot := CharacterBody3D.new()
	world.add_child(robot)
	var stone := RigidBody3D.new()
	stone.gravity_scale = 0
	stone.position = Vector3(0, 0.055, -0.25)
	var shape := BoxShape3D.new()
	shape.size = Vector3(0.320, 0.109, 0.110)
	var collider := CollisionShape3D.new()
	collider.shape = shape
	stone.add_child(collider)
	world.add_child(stone)
	var obstacle := StaticBody3D.new()
	var obstruction := BoxShape3D.new()
	obstruction.size = Vector3(0.1, 0.02, 0.1)
	var obstacle_shape := CollisionShape3D.new()
	obstacle_shape.shape = obstruction
	obstacle.add_child(obstacle_shape)
	obstacle.position = Vector3(0, 0.124, -0.25)
	world.add_child(obstacle)
	var gripper = StackGripper.new()
	robot.add_child(gripper)
	var candidates: Array[RigidBody3D] = [stone]
	gripper.setup(robot, candidates)
	await physics_frame
	await physics_frame
	gripper.try_grasp()
	assert(gripper.held == stone)
	var target := stone.global_transform
	target.origin.y += 0.01
	assert(not gripper.payload_clear(target, true))
	print("PASS stack gripper blocks static overhead obstruction")
	quit()

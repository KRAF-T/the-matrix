extends SceneTree
const Arena = preload("res://arena.gd")
const Gripper = preload("res://gripper.gd")

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var world := Node3D.new()
	root.add_child(world)
	var body := CharacterBody3D.new()
	world.add_child(body)
	var wall := StaticBody3D.new()
	var wall_shape := BoxShape3D.new()
	wall_shape.size = Vector3(1, 0.3, 0.1)
	var wall_collider := CollisionShape3D.new()
	wall_collider.shape = wall_shape
	wall.add_child(wall_collider)
	wall.position = Vector3(0, 0.1, -0.5)
	world.add_child(wall)
	var gripper = Gripper.new()
	body.add_child(gripper)
	var stones: Array[RigidBody3D] = []
	gripper.setup(body, stones)
	var arena := Arena.new()
	arena.robot = body
	arena.evaluation_enabled = true
	await physics_frame
	await physics_frame
	for i in range(90):
		await physics_frame
		arena.move_robot_body(body, gripper, null, Vector3(0, 0.2, 0), 1.0 / 60.0)
	assert(arena.evaluation_collision_ticks.yellow.other > 0)
	assert(arena.evaluation_collision_ticks.yellow.stone == 0)
	print("PASS evaluation collision tick counter")
	arena.free()
	quit()

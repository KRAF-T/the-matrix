extends SceneTree

# Two grippers use the same stone list. Grasp attempts execute serially on the
# physics thread; the first successful grasp freezes the stone immediately.
func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.other_robot.collision_layer = 0
	arena.other_robot.collision_mask = 0
	for i in range(120):
		await physics_frame
	var stone: RigidBody3D = arena.stones[3]
	var first = arena.gripper
	arena.robot.global_position = Vector3(stone.global_position.x, 0, stone.global_position.z + 0.250)
	arena.robot.rotation.y = 0
	var second_body := CharacterBody3D.new()
	arena.add_child(second_body)
	second_body.global_transform = arena.robot.global_transform
	var second = load("res://gripper.gd").new()
	second_body.add_child(second)
	second.setup(second_body, arena.stones)
	first.try_grasp()
	second.try_grasp()
	var ok: bool = first.held == stone and second.held == null and stone.freeze
	first.open()
	second.try_grasp()
	ok = ok and first.held == null and second.held == stone and stone.freeze
	second.open()
	ok = ok and not stone.freeze
	if not ok:
		push_error("Competing grippers failed exclusive grasp or release")
	arena.queue_free()
	quit(0 if ok else 1)

extends SceneTree
## Does the unmodified gripper lift a two-stone stack? No synthetic attachments.
const Gripper = preload("res://gripper.gd")
const StackGripper = preload("res://hardware_lab/stack_gripper.gd")
const Arena = preload("res://arena.gd")

func _initialize() -> void:
	call_deferred("run")

func make_stone(height: float) -> RigidBody3D:
	var body := RigidBody3D.new()
	body.mass = 0.09
	body.can_sleep = false
	var shape := BoxShape3D.new()
	shape.size = Vector3(0.320, 0.109, 0.110)
	var collider := CollisionShape3D.new()
	collider.shape = shape
	body.add_child(collider)
	var visible := MeshInstance3D.new()
	var mesh := BoxMesh.new()
	mesh.size = shape.size
	visible.mesh = mesh
	var material := StandardMaterial3D.new()
	material.albedo_color = Color(0.78, 0.55, 0.28) if height < 0.1 else (Color(0.56, 0.36, 0.17) if height < 0.22 else Color(0.88, 0.68, 0.38))
	visible.material_override = material
	body.add_child(visible)
	body.position = Vector3(0, height, -0.25)
	return body

func trial(experimental: bool, layers: int) -> Dictionary:
	var world := Node3D.new()
	root.add_child(world)
	var camera := Camera3D.new()
	world.add_child(camera)
	camera.position = Vector3(0.65, 0.55, 0.60)
	camera.fov = 40
	camera.look_at(Vector3(0, 0.10, -0.3), Vector3.UP)
	camera.current = true
	var light := DirectionalLight3D.new()
	light.rotation_degrees = Vector3(-50, -30, 0)
	world.add_child(light)
	var overlay := CanvasLayer.new()
	world.add_child(overlay)
	var label := Label.new()
	label.position = Vector2(20, 20)
	label.add_theme_font_size_override("font_size", 24)
	label.text = "Pile libre : %d pierres — " % layers + ("variante levage" if experimental else "pince témoin")
	overlay.add_child(label)
	var floor := StaticBody3D.new()
	var fs := BoxShape3D.new()
	fs.size = Vector3(2, 0.04, 2)
	var fc := CollisionShape3D.new()
	fc.shape = fs
	floor.position.y = -0.02
	floor.add_child(fc)
	world.add_child(floor)
	var floor_visual := MeshInstance3D.new()
	var floor_mesh := BoxMesh.new()
	floor_mesh.size = fs.size
	floor_visual.mesh = floor_mesh
	floor.add_child(floor_visual)
	var robot := CharacterBody3D.new()
	world.add_child(robot)
	var lower := make_stone(0.055)
	var upper := make_stone(0.165)
	world.add_child(lower)
	world.add_child(upper)
	var top: RigidBody3D
	if layers == 3:
		top = make_stone(0.275)
		world.add_child(top)
	var gripper = StackGripper.new() if experimental else Gripper.new()
	robot.add_child(gripper)
	var stones: Array[RigidBody3D] = [lower, upper]
	if top != null:
		stones.append(top)
	gripper.setup(robot, stones)
	for i in range(45):
		await physics_frame
	gripper.try_grasp()
	var selected_lower: bool = gripper.held == lower
	gripper.target_height = 0.065
	var dt := 1.0 / float(Engine.physics_ticks_per_second)
	for i in range(60):
		await physics_frame
		gripper.advance(dt)
	var lift_height: float = gripper.height
	var arena := Arena.new()
	for i in range(60):
		await physics_frame
		arena.move_robot_body(robot, gripper, null, Vector3(0, 0.1, 0), dt)
		gripper.advance(dt)
	var result := {"lift_height_m": lift_height, "robot_travel_m": -robot.position.z,
		"upper_offset_relative_m": (upper.global_position - lower.global_position).length(), "variant": "stack" if experimental else "reference", "selected_lower": selected_lower,
		"layers": layers, "top_height_m": top.global_position.y if top != null else null,
		"top_free": not top.freeze if top != null else null, "target_height_m": 0.065, "actual_gripper_height_m": gripper.height,
		"lower_height_m": lower.global_position.y, "upper_height_m": upper.global_position.y,
		"status": gripper.status, "upper_free": not upper.freeze}
	arena.free()
	world.queue_free()
	await process_frame
	return result

func run() -> void:
	var results := []
	for layers in [2, 3]:
		results.append(await trial(false, layers))
		results.append(await trial(true, layers))
	print("STACK_GRIPPER_COMPARISON ", JSON.stringify(results))
	quit()

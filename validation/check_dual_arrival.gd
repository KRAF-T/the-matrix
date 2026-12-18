extends SceneTree

# Offline evaluation only: places robot models at recorded evaluation poses and
# measures projected mesh AABBs. Not imported by the autonomous controller.
var bounds: Array[float]
func _initialize() -> void:
	call_deferred("run")

func visit(node: Node) -> void:
	if node is MeshInstance3D:
		var mesh := node as MeshInstance3D
		var box := mesh.get_aabb()
		for i in range(8):
			var p := mesh.to_global(box.get_endpoint(i))
			bounds[0] = minf(bounds[0], p.x)
			bounds[1] = maxf(bounds[1], p.x)
			bounds[2] = minf(bounds[2], p.z)
			bounds[3] = maxf(bounds[3], p.z)
	for child in node.get_children(): visit(child)

func run() -> void:
	var snapshot: Variant = JSON.parse_string(FileAccess.get_file_as_string("res://validation/results/perception-dual-corrected-ideal/evaluation.json"))
	if not snapshot is Dictionary:
		push_error("Missing evaluation snapshot")
		quit(1)
		return
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	var data: Dictionary = snapshot.evaluation
	for team in ["yellow", "blue"]:
		var robot: Node3D = arena.robot if team == "yellow" else arena.other_robot
		var position: Array = data.robot_position_godot_m if team == "yellow" else data.opponent_position_godot_m
		var rotation: Array = data.robot_rotation_godot_rad if team == "yellow" else data.opponent_rotation_godot_rad
		robot.position = Vector3(position[0], position[1], position[2])
		robot.rotation = Vector3(rotation[0], rotation[1], rotation[2])
		bounds = [INF, -INF, INF, -INF]
		visit(robot)
		var inside := bounds[0] >= (-1.5 if team == "yellow" else 1.0) and bounds[1] <= (-1.0 if team == "yellow" else 1.5) and bounds[2] >= -.25 and bounds[3] <= .25
		print(team, " projected mesh bounds ", bounds, " in provisional start rectangle: ", inside)
		if not inside:
			quit(1)
			return
	quit(0)

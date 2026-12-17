extends SceneTree

var min_x := INF
var max_x := -INF
var min_z := INF
var max_z := -INF

func _initialize() -> void:
	call_deferred("run")

func visit(node: Node) -> void:
	if node is MeshInstance3D:
		var mesh := node as MeshInstance3D
		var bounds := mesh.get_aabb()
		for i in range(8):
			var point := mesh.to_global(bounds.get_endpoint(i))
			min_x = minf(min_x, point.x)
			max_x = maxf(max_x, point.x)
			min_z = minf(min_z, point.z)
			max_z = maxf(max_z, point.z)
	for child in node.get_children():
		visit(child)

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.robot.position = Vector3(-1.16, 0, 0)
	arena.robot.rotation.y = PI / 2.0
	visit(arena.robot)
	print("Projection robot, mors inclus : x ", min_x, " .. ", max_x, " ; z ", min_z, " .. ", max_z)
	if min_x < -1.5 or max_x > -1.0 or min_z < -0.25 or max_z > 0.25:
		push_error("La projection sort de la zone de départ jaune.")
		quit(1)
		return
	quit(0)

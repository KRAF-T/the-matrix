extends SceneTree

const Lidar = preload("res://lidar.gd")
var target: Node3D
var robot: Node3D

func _initialize() -> void:
	call_deferred("run")

func moving_pose(time: float) -> Transform3D:
	return Transform3D(Basis.IDENTITY, Vector3(0, 0, -time))

func run() -> void:
	robot = Node3D.new()
	root.add_child(robot)
	target = Node3D.new()
	target.position = Vector3(0, 0.39, -1.0)
	target.set_meta("lidar_size", Vector3(2.0, 0.1, 0.1))
	root.add_child(target)
	var obstacles: Array[Node3D] = [target]
	var snapshot := Lidar.scan(robot, obstacles, 0.1)
	assert(snapshot.size() == 450)
	assert(absf(snapshot[0] - 0.95) < 0.001)
	assert(snapshot[225] == 0.0)
	var rolling := Lidar.scan(robot, obstacles, 0.1, moving_pose)
	assert(absf(rolling[0] - 0.95) < 0.001)
	assert(rolling[10] < snapshot[10] - 0.001)
	target.position = Vector3(0, 0.39, -0.02)
	target.set_meta("lidar_size", Vector3(0.1, 0.1, 0.02))
	snapshot = Lidar.scan(robot, obstacles, 0.1)
	assert(snapshot[0] == 0.0)
	target.position.y = 0.1
	snapshot = Lidar.scan(robot, obstacles, 0.1)
	assert(snapshot[0] == 0.0)
	print("LD06: distance, orientation, portée minimale, hauteur et mouvement contrôlés.")
	quit()

extends RefCounted

const POINTS := 450
const MAX_RANGE := 12.0
const HEIGHT := 0.390
const SCAN_PERIOD := 0.1
const MIN_RANGE := 0.02

# A completed turn samples both scripted robot poses at each ray's acquisition time.
static func scan(robot: Node3D, obstacles: Array[Node3D], time: float,
		robot_pose: Callable = Callable(), moving_obstacle: Node3D = null,
		obstacle_pose: Callable = Callable(), venue_pose: Callable = Callable(), sensor_height: float = HEIGHT, scan_period: float = SCAN_PERIOD) -> PackedFloat32Array:
	var result := PackedFloat32Array()
	result.resize(POINTS)
	for i in range(POINTS):
		var ray_time := maxf(0.0, time - scan_period + scan_period * float(i) / POINTS)
		var pose: Transform3D = robot_pose.call(ray_time) if robot_pose.is_valid() else robot.global_transform
		result[i] = cast_ray(pose, obstacles, TAU * float(i) / POINTS, sensor_height, ray_time, moving_obstacle, obstacle_pose, venue_pose)
	return result


static func cast_ray(pose: Transform3D, obstacles: Array[Node3D], angle: float, sensor_height: float = HEIGHT, ray_time: float = 0.0, moving_obstacle: Node3D = null, obstacle_pose: Callable = Callable(), venue_pose: Callable = Callable()) -> float:
	var distance: float = trace(pose, obstacles, angle, Vector3(0, sensor_height, 0), Vector3.ZERO, MAX_RANGE, ray_time, moving_obstacle, obstacle_pose, venue_pose).distance
	return distance if distance >= MIN_RANGE else 0.0


# Boxes are explicit LiDAR proxies; use full 3-D slab intersections so inclined
# beams can enter or leave a target's height and nearer objects occlude farther ones.
static func trace(pose: Transform3D, obstacles: Array[Node3D], angle: float,
		mount: Vector3, rpy: Vector3, max_range: float, ray_time: float = 0.0,
		moving_obstacle: Node3D = null, obstacle_pose: Callable = Callable(),
		venue_pose: Callable = Callable()) -> Dictionary:
	var origin := pose * mount
	var direction := pose.basis * Basis.from_euler(rpy) * Vector3(sin(angle), 0, -cos(angle))
	direction = direction.normalized()
	var nearest := max_range
	var hit: Node3D = null
	for obstacle in obstacles:
		if not is_instance_valid(obstacle):
			continue
		var dims: Vector3 = obstacle.get_meta("lidar_size")
		var transform := obstacle.global_transform
		if moving_obstacle and obstacle.get_parent() == moving_obstacle and obstacle_pose.is_valid():
			transform = obstacle_pose.call(ray_time) * obstacle.transform
		elif obstacle.has_meta("person_index") and venue_pose.is_valid():
			transform = venue_pose.call(obstacle.get_meta("person_index"), ray_time) * obstacle.transform
		var inv := transform.affine_inverse()
		var local_origin := inv * origin
		var local_dir := inv.basis * direction
		var enter := 0.0
		var leave := nearest
		var intersects := true
		for axis in [0, 1, 2]:
			var pos := local_origin[axis]
			var velocity := local_dir[axis]
			var half := dims[axis] / 2.0
			if absf(velocity) < 0.000001:
				if absf(pos) > half:
					intersects = false
					break
			else:
				var a := (-half - pos) / velocity
				var b := (half - pos) / velocity
				enter = maxf(enter, minf(a, b))
				leave = minf(leave, maxf(a, b))
				if enter > leave:
					intersects = false
					break
		if intersects and enter < nearest:
			nearest = enter
			hit = obstacle
	return {"distance": nearest if hit else 0.0,
		"reflectivity": float(hit.get_meta("lidar_reflectivity", 1.0)) if hit else 0.0}

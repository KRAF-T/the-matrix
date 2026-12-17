extends SceneTree

var failures := 0

func check_vector(actual: Vector3, expected: Vector3, tolerance: float, description: String) -> void:
	if actual.distance_to(expected) > tolerance:
		push_error("%s: got %s, expected %s" % [description, actual, expected])
		failures += 1

func _initialize() -> void:
	var imu = load("res://imu.gd").new()
	imu.configure(Vector3.ZERO, Vector3.ZERO)
	var pose := Transform3D.IDENTITY
	imu.reset(pose)
	var stationary: Dictionary = imu.advance(pose, 0.01)
	check_vector(stationary.specific_force_m_s2, Vector3(0, 0, 9.81), 0.001, "stationary gravity")
	check_vector(stationary.angular_velocity_rad_s, Vector3.ZERO, 0.001, "stationary rotation")
	pose.origin.z = -0.0001
	var accelerating: Dictionary = imu.advance(pose, 0.01)
	check_vector(accelerating.specific_force_m_s2, Vector3(1, 0, 9.81), 0.001, "forward acceleration")
	imu.reset(Transform3D.IDENTITY)
	pose = Transform3D(Basis(Vector3.UP, 0.01), Vector3.ZERO)
	var rotating: Dictionary = imu.advance(pose, 0.01)
	check_vector(rotating.angular_velocity_rad_s, Vector3(0, 0, 1), 0.01, "left yaw")
	imu.reset(Transform3D.IDENTITY)
	pose = Transform3D(Basis(Vector3.UP, -0.01), Vector3.ZERO)
	var opposite: Dictionary = imu.advance(pose, 0.01)
	check_vector(opposite.angular_velocity_rad_s, Vector3(0, 0, -1), 0.01, "right yaw")
	imu.reset(Transform3D.IDENTITY)
	pose = Transform3D(Basis(Vector3.UP, 1.0 / 120.0), Vector3.ZERO)
	var small_rotation: Dictionary = imu.advance(pose, 1.0 / 120.0)
	check_vector(small_rotation.angular_velocity_rad_s, Vector3(0, 0, 1), 0.001, "small-angle 120 Hz yaw")
	imu.configure(Vector3.ZERO, Vector3(0, 0, PI / 2))
	imu.reset(Transform3D.IDENTITY)
	pose = Transform3D.IDENTITY
	pose.origin.z = -0.0001
	var mounted: Dictionary = imu.advance(pose, 0.01)
	check_vector(mounted.specific_force_m_s2, Vector3(0, -1, 9.81), 0.001, "mounted axes")
	print("IMU: gravity, acceleration, rotation and mount axes verified.")
	quit(1 if failures else 0)

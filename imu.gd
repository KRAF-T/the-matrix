extends RefCounted
## Ideal six-axis IMU from actual chassis transforms. Axes in robot convention:
## +X forward, +Y left, +Z up. Position is in metres; RPY are radians.

const GODOT_TO_STANDARD := Basis(Vector3(0, -1, 0), Vector3(0, 0, 1), Vector3(-1, 0, 0))
const STANDARD_TO_GODOT := Basis(Vector3(0, 0, -1), Vector3(-1, 0, 0), Vector3(0, 1, 0))
var mounting := Transform3D.IDENTITY
var gravity_world := Vector3(0, -9.81, 0)
var previous_pose := Transform3D.IDENTITY
var previous_velocity := Vector3.ZERO
var initialized := false

func configure(position: Vector3, rpy: Vector3, gravity: float = 9.81) -> void:
	var rotation := Basis(Vector3.RIGHT, rpy.x) * Basis(Vector3.UP, rpy.y) * Basis(Vector3.BACK, rpy.z)
	mounting = Transform3D(STANDARD_TO_GODOT * rotation * GODOT_TO_STANDARD, STANDARD_TO_GODOT * position)
	gravity_world = Vector3(0, -gravity, 0)

func reset(chassis: Transform3D) -> void:
	previous_pose = chassis * mounting
	previous_velocity = Vector3.ZERO
	initialized = true

func advance(chassis: Transform3D, delta: float) -> Dictionary:
	assert(delta > 0.0)
	var current := chassis * mounting
	if not initialized:
		reset(chassis)
	var velocity := (current.origin - previous_pose.origin) / delta
	var acceleration := (velocity - previous_velocity) / delta
	var change := previous_pose.basis.get_rotation_quaternion().inverse() * current.basis.get_rotation_quaternion()
	change = change.normalized()
	if change.w < 0:
		change = Quaternion(-change.x, -change.y, -change.z, -change.w)
	var angular_local := Vector3.ZERO
	if absf(change.get_angle()) > 0.000001:
		angular_local = change.get_axis() * change.get_angle() / delta
	var specific_local := current.basis.inverse() * (acceleration - gravity_world)
	previous_pose = current
	previous_velocity = velocity
	var ideal := {"angular_velocity_rad_s": GODOT_TO_STANDARD * angular_local,
		"specific_force_m_s2": GODOT_TO_STANDARD * specific_local}
	return apply_effects(ideal, delta)

# Extension point for future bias, noise, saturation or quantization models.
# Delivery latency belongs to the scheduler/transport, not this measurement model.
func apply_effects(ideal: Dictionary, _delta: float) -> Dictionary:
	return ideal

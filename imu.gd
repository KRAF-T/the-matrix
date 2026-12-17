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
var effects: Dictionary = {}
var rng := RandomNumberGenerator.new()
var gyro_drift := Vector3.ZERO
var accel_drift := Vector3.ZERO
var elapsed := 0.0

func configure_effects(settings: Dictionary, random_seed: int) -> void:
	effects = settings.duplicate(true)
	rng.seed = random_seed
	gyro_drift = Vector3.ZERO
	accel_drift = Vector3.ZERO
	elapsed = 0.0

func vector_setting(key: String, fallback: Vector3) -> Vector3:
	var value: Array = effects.get(key, [fallback.x, fallback.y, fallback.z])
	return Vector3(float(value[0]), float(value[1]), float(value[2]))

func noise(sigma: float) -> Vector3:
	return Vector3(rng.randfn(0, sigma), rng.randfn(0, sigma), rng.randfn(0, sigma)) if sigma > 0 else Vector3.ZERO

func finish_axis(value: float, quantum: float, limit: float) -> float:
	var result := clampf(value, -limit, limit)
	return roundf(result / quantum) * quantum if quantum > 0 else result

func finish_vector(value: Vector3, prefix: String) -> Vector3:
	var quantum := float(effects.get(prefix + "_quantization", 0.0))
	var limit := float(effects.get(prefix + "_saturation", 1.0e20))
	return Vector3(finish_axis(value.x, quantum, limit), finish_axis(value.y, quantum, limit), finish_axis(value.z, quantum, limit))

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
	var quaternion_vector := Vector3(change.x, change.y, change.z)
	var sine_half_angle := quaternion_vector.length()
	if sine_half_angle > 0.000000001:
		angular_local = quaternion_vector * (2.0 * atan2(sine_half_angle, change.w) / (sine_half_angle * delta))
	var specific_local := current.basis.inverse() * (acceleration - gravity_world)
	previous_pose = current
	previous_velocity = velocity
	var ideal := {"angular_velocity_rad_s": GODOT_TO_STANDARD * angular_local,
		"specific_force_m_s2": GODOT_TO_STANDARD * specific_local}
	return apply_effects(ideal, delta)

# Imperfections apply in the mounted sensor frame; delivery latency is handled by the arena.
func apply_effects(ideal: Dictionary, delta: float) -> Dictionary:
	elapsed += delta
	gyro_drift += noise(float(effects.get("gyro_walk", 0.0)) * sqrt(delta))
	accel_drift += noise(float(effects.get("accel_walk", 0.0)) * sqrt(delta))
	var vibration := sin(TAU * float(effects.get("vibration_hz", 0.0)) * elapsed)
	var gyro: Vector3 = ideal.angular_velocity_rad_s * vector_setting("gyro_scale", Vector3.ONE) + vector_setting("gyro_bias", Vector3.ZERO) + gyro_drift + noise(float(effects.get("gyro_noise", 0.0))) + vector_setting("gyro_vibration", Vector3.ZERO) * vibration
	var accel: Vector3 = ideal.specific_force_m_s2 * vector_setting("accel_scale", Vector3.ONE) + vector_setting("accel_bias", Vector3.ZERO) + accel_drift + noise(float(effects.get("accel_noise", 0.0))) + vector_setting("accel_vibration", Vector3.ZERO) * vibration
	return {"angular_velocity_rad_s": finish_vector(gyro, "gyro"), "specific_force_m_s2": finish_vector(accel, "accel")}

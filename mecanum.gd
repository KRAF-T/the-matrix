extends RefCounted

# Repère du robot : x vers la droite, y vers l'avant, rotation positive vers la gauche.
# Ordre des roues : avant gauche, arrière gauche, avant droite, arrière droite.
static func wheel_speeds(forward: float, right: float, yaw: float,
		radius: float, lever: float, max_speed: float) -> PackedFloat32Array:
	var tangential := PackedFloat32Array([
		forward + right - lever * yaw,
		forward - right - lever * yaw,
		forward - right + lever * yaw,
		forward + right + lever * yaw,
	])
	var peak := 0.0
	for speed in tangential:
		peak = maxf(peak, absf(speed))
	var scale_factor := minf(1.0, max_speed / peak) if peak > 0.0 else 1.0
	for i in range(tangential.size()):
		tangential[i] = tangential[i] * scale_factor / radius
	return tangential


static func body_velocity(wheels: PackedFloat32Array, radius: float, lever: float) -> Vector3:
	var fl := wheels[0] * radius
	var rl := wheels[1] * radius
	var fr := wheels[2] * radius
	var rr := wheels[3] * radius
	return Vector3(
		(fl - rl - fr + rr) / 4.0,
		(fl + rl + fr + rr) / 4.0,
		(-fl - rl + fr + rr) / (4.0 * lever)
	)

extends RefCounted
## Lightweight velocity/traction approximation. Wheel order is FL, RL, FR, RR.
const Mecanum = preload("res://mecanum.gd")
var config: Dictionary = {}
var requested := PackedFloat32Array([0, 0, 0, 0])
var actual := PackedFloat32Array([0, 0, 0, 0])
var delayed: Array[Dictionary] = []
var time := 0.0
var effective := Vector3.ZERO
var surface_traction := [1.0, 1.0, 1.0, 1.0]
var blocked_time := 0.0
var collision_stalled := false
var stalled_command := PackedFloat32Array([0, 0, 0, 0])
var held_target := PackedFloat32Array([0, 0, 0, 0])

func configure(settings: Dictionary) -> void:
	config = settings.duplicate(true)

func advance(command: PackedFloat32Array, delta: float, radius: float, lever: float, payload: bool = false) -> Vector3:
	time += delta
	requested = command.duplicate()
	if collision_stalled:
		var same_direction := false
		var reversed := false
		for i in range(4):
			if absf(command[i]) > 0.00001: same_direction = true
			if command[i] * stalled_command[i] < -0.00001: reversed = true
		if not same_direction or reversed:
			collision_stalled = false
			blocked_time = 0.0
		else:
			var stall_rate := float(config.get("collision_stall_rate_rad_s2", 1000000000.0))
			for i in range(4):
				actual[i] = move_toward(actual[i], 0.0, stall_rate * delta)
			effective = Vector3.ZERO
			return effective
	delayed.append({"time": time, "command": command.duplicate()})
	var delay := float(config.get("motor_delay_s", 0.0))
	while not delayed.is_empty() and delayed[0].time <= time - delay + 0.000000001:
		held_target = delayed.pop_front().command
	var target := held_target
	var gains: Array = config.get("motor_gain", [1.0, 1.0, 1.0, 1.0])
	var radii: Array = config.get("radius_scale", [1.0, 1.0, 1.0, 1.0])
	var traction: Array = config.get("wheel_traction", [1.0, 1.0, 1.0, 1.0])
	var max_speed := float(config.get("max_wheel_rad_s", 1000000.0))
	var acceleration := float(config.get("acceleration_rad_s2", 1000000000.0))
	var deceleration := float(config.get("deceleration_rad_s2", 1000000000.0))
	var payload_scale := float(config.get("payload_acceleration_scale", 1.0)) if payload else 1.0
	var ground := PackedFloat32Array([0, 0, 0, 0])
	for i in range(4):
		var goal := clampf(target[i] * float(gains[i]), -max_speed, max_speed)
		var rate := deceleration if absf(goal) < absf(actual[i]) or goal * actual[i] < 0 else acceleration
		actual[i] = move_toward(actual[i], goal, rate * payload_scale * delta)
		ground[i] = actual[i] * float(radii[i]) * clampf(float(traction[i]) * float(surface_traction[i]), 0.0, 1.0)
	effective = Mecanum.body_velocity(ground, radius, lever)
	effective.x *= 1.0 - clampf(float(config.get("lateral_slip", 0.0)), 0.0, 1.0)
	effective.y *= 1.0 - clampf(float(config.get("longitudinal_slip", 0.0)), 0.0, 1.0)
	effective.z *= 1.0 - clampf(float(config.get("rotational_slip", 0.0)), 0.0, 1.0)
	if bool(config.get("blocked", false)):
		effective = Vector3.ZERO
		if bool(config.get("stall_when_blocked", false)):
			actual.fill(0.0)
	return effective

# Called after collision resolution. Stall applies to the next tick and to this
# tick's encoder integration. This is a threshold approximation, not motor torque.
func resolve_obstruction(blocked: bool, delta: float) -> void:
	if collision_stalled:
		return
	blocked_time = blocked_time + delta if blocked else 0.0
	collision_stalled = blocked and blocked_time >= float(config.get("collision_stall_delay_s", 1.0e20))
	if collision_stalled:
		stalled_command = requested.duplicate()
		var rate := float(config.get("collision_stall_rate_rad_s2", 1000000000.0))
		for i in range(4):
			actual[i] = move_toward(actual[i], 0.0, rate * delta)

extends SceneTree
## Isolated test of the existing simplified rider model; never a physical validation.
## godot --headless --path . --fixed-fps 120 --script res://hardware_lab/v2_stack_friction.gd -- --physics
var arena

func _initialize() -> void:
	call_deferred("run")

func wait_steps(count: int) -> void:
	for i in range(count):
		await physics_frame

func slide_back(distance: float, speed: float, accel: float) -> void:
	var dt := 1.0 / Engine.physics_ticks_per_second
	var peak := minf(speed, sqrt(accel * distance))
	var ramp := peak / accel
	var total := 2.0 * ramp + (distance - peak * ramp) / peak
	arena.set_physics_process(false)
	var t := 0.0
	while t < total:
		t += dt
		var v := minf(peak, minf(accel * t, accel * maxf(total - t, 0.0)))
		arena.robot.global_position += arena.robot.global_basis.z * v * dt
		arena.gripper.advance(dt)
		await physics_frame
	arena.set_physics_process(true)

func trial(mu: float, accel: float) -> Dictionary:
	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.other_robot.collision_layer = 0
	arena.other_robot.collision_mask = 0
	await wait_steps(120)
	var bottom: RigidBody3D = arena.stones[3]
	arena.robot.global_position = Vector3(bottom.global_position.x, 0, bottom.global_position.z + 0.25)
	arena.robot.rotation.y = 0
	var grip = arena.gripper
	grip.carry_stack = true
	grip.stack_friction_mu = mu
	grip.open()
	grip.set_level(0)
	await wait_steps(60)
	grip.close()
	await wait_steps(15)
	var initial: int = grip.riders.size()
	var held: bool = grip.held == bottom
	grip.lift_clearance()
	await wait_steps(40)
	var status_lift: String = grip.status
	await slide_back(0.30, 0.6, accel)
	await wait_steps(5)
	var result := {"mu": mu, "accel_m_s2": accel, "grasped": held, "riders_initial": initial,
		"riders_final": grip.riders.size(), "bottom_held": grip.held == bottom,
		"status_lift": status_lift, "status_final": grip.status}
	arena.queue_free()
	await process_frame
	return result

func run() -> void:
	var results: Array = []
	for mu in [0.2, 0.4, 0.7]:
		for accel in [0.5, 1.8, 3.0, 5.0]:
			var row: Dictionary = await trial(mu, accel)
			results.append(row)
			print(JSON.stringify(row))
	print("RESULTS ", JSON.stringify(results))
	quit(0)

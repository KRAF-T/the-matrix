extends SceneTree

const NAMES := ["stationary", "straight_braking", "lateral", "rotation", "combined", "square", "reduced_traction", "lateral_slip", "one_wheel", "border", "blockage", "recovery", "payload"]
const DT := 1.0 / 120.0
var arena

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	for stone in arena.stones:
		stone.collision_layer = 0
	arena.other_robot.collision_layer = 0
	arena.imu_model.configure_effects(arena.dynamics_profile.imu, int(arena.dynamics_profile.imu.get("random_seed", 2)))
	var rows: Array = []
	var baseline: Dictionary = arena.dynamics_profile.drivetrain.duplicate(true)
	for scenario in NAMES:
		arena.match_started = false
		arena.simulation_time = 0.0
		arena.robot.global_position = Vector3(0, 0, -0.7 if scenario == "border" else 0)
		arena.robot.rotation.y = 0
		arena.encoder_angles.fill(0)
		arena.encoder_samples.clear()
		arena.imu_samples.clear()
		arena.pending_encoders.clear()
		arena.pending_imu.clear()
		arena.gripper.held = null
		var cfg := baseline.duplicate(true)
		if scenario == "reduced_traction" or scenario == "recovery":
			cfg.surface_zones = [{"bounds_xz": [-2, 2, -2, 2], "traction": 0.35}]
		if scenario == "lateral_slip": cfg.lateral_slip = 0.65
		if scenario == "one_wheel": cfg.wheel_traction = [0.2, 1, 1, 1]
		if scenario == "blockage":
			cfg.blocked = true
		if scenario == "border":
			# Isolate a head-on impact; asymmetric motors otherwise cause wall sliding.
			cfg.motor_gain = [1, 1, 1, 1]
			cfg.radius_scale = [1, 1, 1, 1]
			cfg.wheel_traction = [1, 1, 1, 1]
			cfg.collision_stall_delay_s = 0.12
			cfg.collision_stall_rate_rad_s2 = 1000000.0
		arena.dynamics_profile.drivetrain = cfg
		arena.drivetrain = load("res://drivetrain.gd").new()
		arena.drivetrain.configure(cfg)
		arena.imu_model.reset(arena.robot.global_transform)
		if scenario == "payload":
			var stone: RigidBody3D = arena.stones[0]
			stone.freeze = true
			stone.global_transform = arena.robot.global_transform * Transform3D(Basis.IDENTITY, Vector3(0, 0.3, -0.45))
			arena.gripper.held = stone
			arena.gripper.held_relative = arena.robot.global_transform.affine_inverse() * stone.global_transform
		arena.match_started = true
		arena.remote_deadline = 100.0
		for step in range(180):
			var command := Vector3.ZERO
			match scenario:
				"straight_braking": command = Vector3(0, 0.65 if step < 100 else 0, 0)
				"lateral", "lateral_slip": command = Vector3(0.65, 0, 0)
				"rotation": command = Vector3(0, 0, 0.65)
				"combined": command = Vector3(0.3, 0.4, 0.35)
				"square":
					var phase := int(step / 45)
					command = [Vector3(0, 0.4, 0), Vector3(0.4, 0, 0), Vector3(0, -0.4, 0), Vector3(-0.4, 0, 0)][phase]
				"stationary": command = Vector3.ZERO
				_: command = Vector3(0, 0.65, 0)
			# drivetrain.configure() deep-copies cfg: restore traction on the active model (AUDIT-MECANUM-001).
			if scenario == "recovery" and step == 90: arena.drivetrain.config.surface_zones = []
			arena.remote_drive = command
			await physics_frame
			var state: Dictionary = arena.evaluation_state()
			var encoder: Dictionary = arena.encoder_samples.back() if not arena.encoder_samples.is_empty() else {}
			var imu: Dictionary = arena.imu_samples.back() if not arena.imu_samples.is_empty() else {}
			rows.append({"scenario": scenario, "step": step, "time": arena.simulation_time,
				"position": state.robot_position_godot_m, "yaw": state.robot_rotation_godot_rad[1],
				"velocity": state.actual_body_velocity, "wheel_inferred": state.wheel_inferred_body_velocity,
				"requested": state.requested_wheel_rad_s, "actual": state.actual_wheel_rad_s,
				"surface": state.surface_traction, "stalled": state.collision_stalled,
				"encoder": encoder, "imu": imu})
		arena.gripper.held = null
	var file := FileAccess.open("/tmp/wheel-scenarios-" + OS.get_environment("WHEEL_PROFILE") + ".json", FileAccess.WRITE)
	file.store_string(JSON.stringify(rows))
	print("Saved ", rows.size(), " samples")
	quit()

extends SceneTree
## Three free rigid bodies on an imposed-motion support: no attachment and no robot gripper.
## Output is a JSONL record of actual simulated body poses, not a scored match.
var world: Node3D
var output: FileAccess
var params: Dictionary
var dt: float

func _initialize() -> void:
	call_deferred("run")

func box_shape(size: Vector3) -> CollisionShape3D:
	var collider := CollisionShape3D.new()
	var shape := BoxShape3D.new()
	shape.size = size
	shape.margin = 0.001
	collider.shape = shape
	return collider

func add_carton(pos: Vector3, mass: float, mu: float, size: Vector3) -> RigidBody3D:
	var carton := RigidBody3D.new()
	carton.mass = mass
	carton.can_sleep = false
	carton.continuous_cd = true
	var material := PhysicsMaterial.new()
	material.friction = mu
	material.bounce = 0.0
	carton.physics_material_override = material
	carton.add_child(box_shape(size))
	carton.position = pos
	world.add_child(carton)
	return carton

func add_support(mu: float, force_support_friction: bool) -> AnimatableBody3D:
	var support := AnimatableBody3D.new()
	support.sync_to_physics = true
	var surface := PhysicsMaterial.new()
	surface.friction = mu
	surface.rough = force_support_friction
	surface.bounce = 0.0
	support.physics_material_override = surface
	support.add_child(box_shape(Vector3(0.44, 0.02, 0.22)))
	support.position.y = 0.25
	world.add_child(support)
	return support

func vec(v: Vector3) -> Array:
	return [v.x, v.y, v.z]

func snapshot(cartons: Array, support: AnimatableBody3D, index: int, elapsed: float, speed: float, omega: float) -> Dictionary:
	var poses := []
	for carton: RigidBody3D in cartons:
		var q := carton.global_basis.get_rotation_quaternion()
		poses.append({"position_m":vec(carton.global_position), "quaternion_xyzw":[q.x,q.y,q.z,q.w],
			"velocity_m_s":vec(carton.linear_velocity),"angular_velocity_rad_s":vec(carton.angular_velocity),
			"relative_to_support_m":vec(support.to_local(carton.global_position)),
			"tilt_deg":rad_to_deg(acos(clampf(carton.global_basis.y.normalized().dot(Vector3.UP),-1.0,1.0)))})
	return {"kind":"sample","trial":index,"t_s":elapsed,"support_position_m":vec(support.global_position),
		"support_yaw_rad":support.global_rotation.y,"command_speed_m_s":speed,"command_omega_rad_s":omega,
		"cartons":poses}

func trial(index: int, mass: float, mu: float, support_mu: float, force_support_friction: bool, accel: float, turn: float, size: Vector3) -> Dictionary:
	world = Node3D.new()
	root.add_child(world)
	var floor := StaticBody3D.new()
	var floor_material := PhysicsMaterial.new()
	floor_material.friction = mu
	floor.physics_material_override = floor_material
	floor.add_child(box_shape(Vector3(10, 0.04, 10)))
	floor.position.y = -0.02
	world.add_child(floor)
	var support := add_support(support_mu,force_support_friction)
	var cartons := []
	for layer in range(3):
		cartons.append(add_carton(Vector3(0,0.26+size.y*(layer+0.5)+0.001*layer,0),mass,mu,size))
	for _i in range(int(round(float(params.settle_s)/dt))):
		await physics_frame
	var initial := snapshot(cartons,support,index,0.0,0.0,0.0)
	var initial_positions: Array = []
	var settled_ok := true
	for layer in range(3):
		var c: Dictionary = initial.cartons[layer]
		initial_positions.append(c.relative_to_support_m)
		var p: Array = c.relative_to_support_m
		var v: Array = c.velocity_m_s
		if absf(float(p[1]) - (0.01 + size.y * (layer + 0.5))) > 0.01 or Vector3(v[0],v[1],v[2]).length() > 0.05 or float(c.tilt_deg) > 5.0:
			settled_ok = false
	var max_platform_slip := [0.0,0.0,0.0]
	var max_stack_shear := [0.0,0.0,0.0]
	var max_tilt := [0.0,0.0,0.0]
	var min_center_y := [1000.0,1000.0,1000.0]
	var speed := 0.0
	var omega := 0.0
	var support_pos := support.position
	var offset := Vector3(0,0,-0.25)
	var pivot := support_pos - offset
	var yaw := 0.0
	var sample_every := maxi(1,int(round(float(params.physics_hz)/float(params.sample_hz))))
	var steps := int(round(float(params.duration_s)/dt))
	output.store_line(JSON.stringify({"kind":"trial","trial":index,"mass_kg":mass,"friction_assumed":mu,
		"support_friction_assumed":support_mu,"support_friction_forced":force_support_friction,
		"accel_m_s2":accel,"peak_turn_rad_s":turn,"initial":initial}))
	for tick in range(steps+1):
		await physics_frame
		var t := tick * dt
		var record := snapshot(cartons,support,index,t,speed,omega)
		var bottom: Array = record.cartons[0].relative_to_support_m
		var bottom0: Array = initial_positions[0]
		for layer in range(3):
			var c: Dictionary = record.cartons[layer]
			var p: Array = c.relative_to_support_m
			var p0: Array = initial_positions[layer]
			max_platform_slip[layer] = maxf(max_platform_slip[layer],Vector2(p[0]-p0[0],p[2]-p0[2]).length())
			max_stack_shear[layer] = maxf(max_stack_shear[layer],Vector2((p[0]-bottom[0])-(p0[0]-bottom0[0]),(p[2]-bottom[2])-(p0[2]-bottom0[2])).length())
			max_tilt[layer] = maxf(max_tilt[layer],float(c.tilt_deg))
			min_center_y[layer] = minf(min_center_y[layer],float(c.position_m[1]))
		if tick % sample_every == 0 or tick == steps:output.store_line(JSON.stringify(record))
		if tick == steps:break
		# Acceleration and braking of an imposed support; no motor or wheel dynamics.
		var linear_target := minf(float(params.max_translation_speed_m_s),accel * 0.6) if t < 1.3 else 0.0
		var turn_target := turn if t < 1.3 else 0.0
		speed = move_toward(speed,linear_target,accel*dt)
		omega = move_toward(omega,turn_target,float(params.angular_acceleration_rad_s2)*dt)
		pivot.z -= speed*dt
		yaw += omega*dt
		support_pos = pivot + Basis(Vector3.UP,yaw) * offset
		support.transform = Transform3D(Basis(Vector3.UP,yaw),support_pos)
	var result := {"kind":"result","trial":index,"mass_kg":mass,"friction_assumed":mu,
		"support_friction_assumed":support_mu,"support_friction_forced":force_support_friction,
		"accel_m_s2":accel,"peak_turn_rad_s":turn,"max_support_relative_m":max_platform_slip,
		"max_stack_shear_m":max_stack_shear,"max_tilt_deg":max_tilt,"min_center_y_m":min_center_y,
		"fallen":min_center_y[1] < 0.24 or min_center_y[2] < 0.24,
		"settled_ok":settled_ok,"settled_free":not cartons[0].freeze and not cartons[1].freeze and not cartons[2].freeze}
	output.store_line(JSON.stringify(result))
	print("TRIAL ", JSON.stringify(result))
	world.queue_free()
	await process_frame
	return result

func run() -> void:
	var config_path := "res://hardware_lab/configs/carton_physics.json"
	var output_path := ""
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--carton-config="):config_path=arg.trim_prefix("--carton-config=")
		if arg.begins_with("--carton-output="):output_path=arg.trim_prefix("--carton-output=")
	if output_path.is_empty():
		push_error("--carton-output is required")
		quit(2)
		return
	var file := FileAccess.open(config_path,FileAccess.READ)
	if file == null:
		push_error("cannot open carton config")
		quit(2)
		return
	var parsed: Variant = JSON.parse_string(file.get_as_text())
	if not parsed is Dictionary:
		push_error("invalid carton config")
		quit(2)
		return
	params = parsed
	Engine.physics_ticks_per_second = int(params.physics_hz)
	dt = 1.0 / float(params.physics_hz)
	output = FileAccess.open(output_path,FileAccess.WRITE)
	if output == null:
		push_error("cannot open output")
		quit(2)
		return
	var dimensions: Array = params.stone_size_m
	var size := Vector3(float(dimensions[0]),float(dimensions[1]),float(dimensions[2]))
	var cases := []
	for mass in params.mass_values_kg:
		for mu in params.friction_values:
			var support_values: Array = params.get("support_friction_values", [])
			var forced := not support_values.is_empty()
			if not forced:support_values = [mu]
			for support_mu in support_values:
				for acceleration in params.acceleration_values_m_s2:
					cases.append([float(mass),float(mu),float(support_mu),forced,float(acceleration),0.0])
				for speed in params.rotation_values_rad_s:
					cases.append([float(mass),float(mu),float(support_mu),forced,0.0,float(speed)])
				cases.append([float(mass),float(mu),float(support_mu),forced,float(params.combined_acceleration_m_s2),float(params.combined_rotation_rad_s)])
	for i in range(cases.size()):
		await trial(i,cases[i][0],cases[i][1],cases[i][2],cases[i][3],cases[i][4],cases[i][5],size)
	output.flush()
	output.close()
	print("DONE ",cases.size())
	quit()

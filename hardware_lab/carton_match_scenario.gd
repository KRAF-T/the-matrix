extends SceneTree
## Full 100 s match clock, full table and scripted opponent. The yellow robot is
## staged at a known stack before match start; open-loop commands, no sensor use.
var arena
var output: FileAccess
var hz := 120
var profile := "fast"
var friction := 0.4

func _initialize() -> void:
	call_deferred("run")

func xyz(v: Vector3) -> Array:
	return [v.x,v.y,v.z]

func run() -> void:
	var path := ""
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--out="): path = arg.trim_prefix("--out=")
		if arg.begins_with("--hz="): hz = int(arg.trim_prefix("--hz="))
		if arg.begins_with("--profile="): profile = arg.trim_prefix("--profile=")
		if arg.begins_with("--mu="): friction = float(arg.trim_prefix("--mu="))
	if path.is_empty() or hz not in [120,240,480] or profile not in ["fast","gentle"] or friction < 0 or friction > 1:
		push_error("pass --out=PATH --hz=120|240|480")
		quit(2)
		return
	Engine.physics_ticks_per_second = hz
	output = FileAccess.open(path,FileAccess.WRITE)
	if output == null:
		quit(2)
		return
	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	# Existing table stack, no stone teleport and no collision layer changes.
	var bottom: RigidBody3D = arena.stones[6]
	var middle: RigidBody3D = arena.stones[7]
	var top: RigidBody3D = arena.stones[8]
	for stone in [bottom,middle,top]:
		var mat := PhysicsMaterial.new()
		mat.friction = friction
		stone.physics_material_override = mat
	arena.robot.global_position = bottom.global_position + Vector3(0, -bottom.global_position.y, 0.25)
	arena.robot.rotation.y = 0
	for i in range(int(hz*1.5)): await physics_frame
	arena.gripper.carry_stack = false
	arena.gripper.close()
	for i in range(int(hz*0.25)):
		arena.gripper.advance(1.0/hz)
		await physics_frame
	var grasped: bool = arena.gripper.held == bottom
	arena.gripper.lift_clearance()
	for i in range(int(hz*0.5)):
		arena.gripper.advance(1.0/hz)
		await physics_frame
	var lifted: bool = arena.gripper.height > .064
	var initial_rel := [bottom.to_local(middle.global_position),bottom.to_local(top.global_position)]
	arena.match_mode = true
	arena.match_started = true
	arena.simulation_time = 0.0
	arena.evaluation_enabled = true
	var max_shear := 0.0
	var min_top_y := 10.0
	var free_always := true
	var robot_distance := 0.0
	var opponent_distance := 0.0
	var last_robot: Vector3 = arena.robot.global_position
	var last_opponent: Vector3 = arena.other_robot.global_position
	var held_ticks := 0
	var measured_ticks := 0
	var first_shear_50mm_s := -1.0
	var first_top_below_stack_s := -1.0
	var actual_command := Vector3.ZERO
	var total_yaw := 0.0
	var last_yaw: float = arena.robot.rotation.y
	var dt := 1.0/hz
	for tick in range(int(100.1*hz)):
		var t: float = arena.simulation_time
		# Timed open-loop movements; active scripted opponent stays enabled.
		var cycle := fposmod(t, 16.0)
		var command := Vector3.ZERO
		if cycle < 2.5: command = Vector3(0,-0.45,0)
		elif cycle < 4.0: command = Vector3(0,0,0.25)
		elif cycle < 6.5: command = Vector3(0,0.45,0)
		elif cycle < 8.0: command = Vector3(0,0,-0.25)
		if profile == "gentle":
			command.y *= 0.55
			command.z *= 0.60
			actual_command.y = move_toward(actual_command.y,command.y,0.25/arena.robot_speed*dt)
			actual_command.z = move_toward(actual_command.z,command.z,0.60/arena.robot_turn_rate*dt)
			command = actual_command
		arena.remote_drive = command
		arena.remote_deadline = Time.get_ticks_msec()/1000.0 + 60.0
		arena.physics_step(dt)
		await physics_frame
		robot_distance += arena.robot.global_position.distance_to(last_robot)
		opponent_distance += arena.other_robot.global_position.distance_to(last_opponent)
		last_robot = arena.robot.global_position
		last_opponent = arena.other_robot.global_position
		total_yaw += absf(wrapf(arena.robot.rotation.y-last_yaw,-PI,PI))
		last_yaw = arena.robot.rotation.y
		if arena.gripper.held == bottom: held_ticks += 1
		measured_ticks += 1
		for k in range(2):
			var s: RigidBody3D = middle if k == 0 else top
			var rel: Vector3 = bottom.to_local(s.global_position) - initial_rel[k]
			max_shear = maxf(max_shear,Vector2(rel.x,rel.z).length())
			free_always = free_always and not s.freeze
		if max_shear > 0.05 and first_shear_50mm_s < 0: first_shear_50mm_s = arena.simulation_time
		if top.global_position.y < bottom.global_position.y + 0.05 and first_top_below_stack_s < 0: first_top_below_stack_s = arena.simulation_time
		min_top_y = minf(min_top_y,top.global_position.y)
		if tick % int(hz/10) == 0 or arena.match_ended:
			var stones := []
			for s in [bottom,middle,top]:
				var q: Quaternion = s.global_basis.get_rotation_quaternion()
				stones.append({"position_m":xyz(s.global_position),"quaternion_xyzw":[q.x,q.y,q.z,q.w],"freeze":s.freeze})
			output.store_line(JSON.stringify({"kind":"sample","t_s":arena.simulation_time,"robot_position_m":xyz(arena.robot.global_position),"robot_yaw_rad":arena.robot.rotation.y,"opponent_position_m":xyz(arena.other_robot.global_position),"cartons":stones,"holding":arena.gripper.held==bottom,"command":xyz(command)}))
		if arena.match_ended: break
	var result := {"kind":"result","hz":hz,"profile":profile,"friction_assumed":friction,"grasped":grasped,"lifted":lifted,"ended":arena.match_ended,"end_reason":arena.match_end_reason,"duration_s":arena.simulation_time,"upper_free_always":free_always,"held_fraction":float(held_ticks)/float(maxi(1,measured_ticks)),"max_shear_m":max_shear,"first_shear_50mm_s":first_shear_50mm_s,"first_top_below_stack_s":first_top_below_stack_s,"min_top_height_m":min_top_y,"robot_distance_m":robot_distance,"total_rotation_rad":total_yaw,"collision_ticks":arena.evaluation_collision_ticks,"opponent_distance_m":opponent_distance,"initial_position_staged":true,"opponent":"built-in scripted","commands":"open loop timed","scenario":"physics_step full match clock; no supervisor, SDK or scoring"}
	output.store_line(JSON.stringify(result))
	output.close()
	print(JSON.stringify(result))
	arena.queue_free()
	quit()

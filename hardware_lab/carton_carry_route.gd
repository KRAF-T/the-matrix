extends SceneTree
## Paired free-stack route: same distances and yaw, different velocity limits.
## Ground truth is used only by this laboratory driver and its measurements.
var output: FileAccess
var hz := 240
var friction := 0.2
var profile := "gentle"
func _initialize() -> void: call_deferred("run")
func xyz(v: Vector3) -> Array: return [v.x,v.y,v.z]
func run() -> void:
	var path := ""
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--out="): path=arg.trim_prefix("--out=")
		if arg.begins_with("--hz="): hz=int(arg.trim_prefix("--hz="))
		if arg.begins_with("--mu="): friction=float(arg.trim_prefix("--mu="))
		if arg.begins_with("--profile="): profile=arg.trim_prefix("--profile=")
	if path.is_empty() or hz not in [120,240,480] or profile not in ["fast","gentle"] or friction<0 or friction>1:
		push_error("invalid arguments")
		quit(2)
		return
	Engine.physics_ticks_per_second=hz
	output=FileAccess.open(path,FileAccess.WRITE)
	if output==null:
		quit(2)
		return
	var arena=load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	arena.other_robot.collision_layer=0
	arena.other_robot.collision_mask=0
	var stack: Array[RigidBody3D] = [arena.stones[0],arena.stones[1],arena.stones[2]]
	for stone in stack:
		stone.can_sleep=false
		var material:=PhysicsMaterial.new()
		material.friction=friction
		stone.physics_material_override=material
	arena.robot.rotation.y=stack[0].global_rotation.y
	arena.robot.global_position=stack[0].global_position+Vector3(0,-stack[0].global_position.y,0)+Vector3(0,0,.25).rotated(Vector3.UP,arena.robot.rotation.y)
	var dt:=1.0/hz
	for i in range(int(1.5*hz)): await physics_frame
	var grip=arena.gripper
	grip.carry_stack=false
	grip.close()
	for i in range(int(.25*hz)):
		grip.advance(dt)
		await physics_frame
	var grasped: bool=grip.held==stack[0]
	grip.lift_clearance()
	for i in range(int(.5*hz)):
		grip.advance(dt)
		await physics_frame
	var lifted: bool=grip.height>.064
	var initial: Array=[stack[0].to_local(stack[1].global_position),stack[0].to_local(stack[2].global_position)]
	var speed_limit:=.12 if profile=="gentle" else .30
	var accel:=.25 if profile=="gentle" else 3.0
	var yaw_limit:=.35 if profile=="gentle" else .8
	var yaw_accel:=.6 if profile=="gentle" else 2.0
	var phase:=0
	var progress:=0.0
	var phase_duration:=0.0
	var velocity:=0.0
	var angular:=0.0
	var max_shear:=0.0
	var max_tilt:=0.0
	var always_free:=true
	var held_always:=grasped
	var total_distance:=0.0
	var total_angle:=0.0
	var robot_start: Vector3=arena.robot.global_position
	var ticks:=0
	while phase<3 and phase_duration<20.0:
		var old_pos: Vector3=arena.robot.global_position
		var old_yaw: float=arena.robot.rotation.y
		var target: float=.30 if phase==0 else (.80 if phase==1 else .15)
		var remain:=maxf(0.0,target-progress)
		if phase==1:
			angular=move_toward(angular,minf(yaw_limit,sqrt(2.0*yaw_accel*remain)),yaw_accel*dt)
		else:
			velocity=move_toward(velocity,minf(speed_limit,sqrt(2.0*accel*remain)),accel*dt)
		arena.move_robot_body(arena.robot,grip,null,Vector3(0,-velocity,angular),dt)
		grip.advance(dt)
		await physics_frame
		var distance: float=arena.robot.global_position.distance_to(old_pos)
		var angle: float=absf(wrapf(arena.robot.rotation.y-old_yaw,-PI,PI))
		total_distance+=distance
		total_angle+=angle
		progress+=angle if phase==1 else distance
		phase_duration+=dt
		for k in range(2):
			var relative: Vector3=stack[0].to_local(stack[k+1].global_position)-initial[k]
			max_shear=maxf(max_shear,Vector2(relative.x,relative.z).length())
			max_tilt=maxf(max_tilt,rad_to_deg(acos(clampf(stack[k+1].global_basis.y.normalized().dot(Vector3.UP),-1,1))))
			always_free=always_free and not stack[k+1].freeze
		held_always=held_always and grip.held==stack[0]
		if ticks % int(hz/30)==0:
			var stones:=[]
			for s in stack:
				var q: Quaternion=s.global_basis.get_rotation_quaternion()
				stones.append({"position_m":xyz(s.global_position),"quaternion_xyzw":[q.x,q.y,q.z,q.w]})
			output.store_line(JSON.stringify({"kind":"sample","t_s":ticks*dt,"phase":phase,"robot_position_m":xyz(arena.robot.global_position),"robot_yaw_rad":arena.robot.rotation.y,"cartons":stones}))
		ticks+=1
		if progress>=target and velocity<=accel*dt and angular<=yaw_accel*dt:
			phase+=1
			progress=0.0
			phase_duration=0.0
			velocity=0.0
			angular=0.0
	var result={"kind":"result","hz":hz,"mu":friction,"profile":profile,"grasped":grasped,"lifted":lifted,"held_always":held_always,"upper_free_always":always_free,"complete":phase==3,"phase":phase,"duration_s":ticks*dt,"robot_distance_m":total_distance,"rotation_rad":total_angle,"max_shear_m":max_shear,"max_tilt_deg":max_tilt,"top_height_m":stack[2].global_position.y}
	output.store_line(JSON.stringify(result))
	output.close()
	print(JSON.stringify(result))
	arena.queue_free()
	quit()

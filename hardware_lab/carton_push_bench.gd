extends SceneTree
## Production robot motion + drivetrain with one free carton (or fixed wall).
const Mecanum=preload("res://mecanum.gd")
const Drive=preload("res://drivetrain.gd")
const RevDrive=preload("res://revd_drivetrain.gd")
var hz:=120
var outfile: FileAccess
var test_mass:=.09
var test_friction:=.4
var drive_kind:="standard"
var robot_mass:=6.0
var scenarios: Array = ["empty","flat","upright","end_on","trapped","wall","carried_flat","carried_trapped"]
func _initialize() -> void: call_deferred("run")
func shape(size:Vector3) -> CollisionShape3D:
	var c:=CollisionShape3D.new()
	var box:=BoxShape3D.new()
	box.size=size
	box.margin=.001
	c.shape=box
	return c
func xyz(v:Vector3) -> Array: return [v.x,v.y,v.z]
func trial(kind:String,mass:float,mu:float) -> void:
	var arena=load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	arena.sensor_mode=true
	arena.evaluation_enabled=true
	arena.other_robot.collision_layer=0
	arena.other_robot.collision_mask=0
	for s in arena.stones:
		s.collision_layer=0
		s.collision_mask=0
	arena.robot.global_position=Vector3(0,0,0)
	arena.robot.rotation.y=0
	var carried:RigidBody3D
	if kind.begins_with("carried_"):
		carried=RigidBody3D.new()
		carried.mass=mass
		carried.collision_mask=3
		carried.position=Vector3(0,.055,-.25)
		carried.add_child(shape(Vector3(.320,.109,.110)))
		arena.add_child(carried)
		arena.stones.append(carried)
	var box:RigidBody3D
	if kind != "empty" and kind != "wall":
		box=RigidBody3D.new()
		box.mass=mass
		box.collision_mask=3
		box.can_sleep=false
		box.continuous_cd=true
		var mat:=PhysicsMaterial.new()
		mat.friction=mu
		box.physics_material_override=mat
		box.add_child(shape(Vector3(.320,.109,.110)))
		box.position=Vector3(0,.055,-.45)
		if kind=="upright":
			box.rotation.z=PI/2
			box.position.y=.16
		if kind=="end_on":
			box.rotation.y=PI/2
			box.position.z=-.56
		arena.add_child(box)
	if kind=="wall" or kind=="trapped" or kind=="carried_trapped":
		var wall:=StaticBody3D.new()
		wall.add_child(shape(Vector3(.8,.3,.04)))
		wall.position=Vector3(0,.15,-.65 if kind in ["trapped","carried_trapped"] else -.45)
		arena.add_child(wall)
	arena.robot_mass_kg=robot_mass
	var model=RevDrive.new() if drive_kind=="revd" else Drive.new()
	if drive_kind=="revd":
		model.configure({"mass_kg":robot_mass})
	else:
		model.configure({"acceleration_rad_s2":70.0,"deceleration_rad_s2":95.0,"max_wheel_rad_s":18.0,
			"collision_stall_delay_s":.3,"collision_stall_rate_rad_s2":200.0})
	var dt:=1.0/hz
	for i in range(int(hz*1.5)): await physics_frame
	if carried:
		arena.gripper.try_grasp()
		arena.gripper.target_height=.065
		for i in range(int(hz*.5)):
			arena.gripper.advance(dt)
			await physics_frame
	var payload_acquired:bool=carried==null or arena.gripper.held==carried
	var initial_robot:Vector3=arena.robot.global_position
	var initial_box:Vector3=box.global_position if box else Vector3.ZERO
	var first_stall:float=-1
	var radius:=.03 if drive_kind=="revd" else .042
	var lever:=.235 if drive_kind=="revd" else .2135
	var wheel_rates=Mecanum.wheel_speeds(.2,0,0,radius,lever,.35)
	for tick in range(int(hz*4.0)+1):
		var command:Vector3=model.advance(wheel_rates,dt,radius,lever,false)
		arena.move_robot_body(arena.robot,arena.gripper,model,command,dt)
		arena.gripper.advance(dt)
		await physics_frame
		if model.collision_stalled and first_stall<0:first_stall=tick*dt
		if tick%int(hz/20)==0:
			outfile.store_line(JSON.stringify({"kind":"sample","scenario":kind,"mass_kg":mass,"mu":mu,"hz":hz,"t_s":tick*dt,"robot_m":xyz(arena.robot.global_position),"box_m":xyz(box.global_position) if box else null,"stalled":model.collision_stalled}))
	var result={"kind":"result","scenario":kind,"mass_kg":mass,"mu":mu,"hz":hz,"drive_kind":drive_kind,"assumed_robot_mass_kg":robot_mass,"payload_acquired":payload_acquired,"payload_still_held":arena.gripper.held==carried if carried else null,"robot_travel_m":initial_robot.distance_to(arena.robot.global_position),"carton_travel_m":initial_box.distance_to(box.global_position) if box else null,"stall_s":first_stall,"collision_ticks":arena.evaluation_collision_ticks.yellow,"carton_free":not box.freeze if box else null,"carton_final_m":xyz(box.global_position) if box else null}
	outfile.store_line(JSON.stringify(result))
	print(JSON.stringify(result))
	arena.queue_free()
	await process_frame
func run() -> void:
	var path:=""
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--out="):path=arg.trim_prefix("--out=")
		if arg.begins_with("--hz="):hz=int(arg.trim_prefix("--hz="))
		if arg.begins_with("--mass="):test_mass=float(arg.trim_prefix("--mass="))
		if arg.begins_with("--mu="):test_friction=float(arg.trim_prefix("--mu="))
		if arg.begins_with("--drive="):drive_kind=arg.trim_prefix("--drive=")
		if arg.begins_with("--robot-mass="):robot_mass=float(arg.trim_prefix("--robot-mass="))
		if arg.begins_with("--scenarios="):scenarios=Array(arg.trim_prefix("--scenarios=").split(","))
	if path.is_empty() or hz not in [120,240] or test_mass<=0 or test_friction<0 or test_friction>1 or drive_kind not in ["standard","revd"] or robot_mass<=0:
		quit(2)
		return
	Engine.physics_ticks_per_second=hz
	outfile=FileAccess.open(path,FileAccess.WRITE)
	if outfile==null:
		quit(2)
		return
	for scenario in scenarios:
		if scenario not in ["empty","flat","upright","end_on","trapped","wall","carried_flat","carried_trapped"]:
			push_error("unknown scenario")
			quit(2)
			return
		await trial(scenario,test_mass,test_friction)
	outfile.close()
	quit()

extends SceneTree
## Experimental full-arena robot, actual gripper, lower carton held kinematically;
## the two upper cartons remain free. Commands are imposed body velocities.
var arena
var out: FileAccess
var hz := 240

func _initialize() -> void:
	call_deferred("run")

func frame_wait(n: int) -> void:
	for i in range(n): await physics_frame

func pose(v: Vector3) -> Array:
	return [v.x,v.y,v.z]

func trial(mode: String, mu: float) -> Dictionary:
	arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.set_physics_process(false)
	arena.other_robot.collision_layer = 0
	arena.other_robot.collision_mask = 0
	for stone in arena.stones:
		stone.collision_layer = 0
		stone.collision_mask = 0
	var stack: Array[RigidBody3D] = []
	for i in range(3):
		var s: RigidBody3D = arena.stones[0+i]
		s.collision_layer = 1
		s.collision_mask = 3
		s.can_sleep = false
		var material := PhysicsMaterial.new()
		material.friction = mu
		s.physics_material_override = material
		s.linear_velocity = Vector3.ZERO
		s.angular_velocity = Vector3.ZERO
		stack.append(s)
	arena.robot.rotation.y = stack[0].global_rotation.y
	arena.robot.global_position = stack[0].global_position + Vector3(0,-stack[0].global_position.y,0) + Vector3(0,0,0.25).rotated(Vector3.UP,arena.robot.rotation.y)
	await frame_wait(int(hz*1.5))
	var grip = arena.gripper
	grip.carry_stack = false
	grip.close()
	for i in range(int(hz*0.25)):
		grip.advance(1.0/hz)
		await physics_frame
	var grasped: bool = grip.held == stack[0]
	grip.lift_clearance()
	for i in range(int(hz*0.5)):
		grip.advance(1.0/hz)
		await physics_frame
	var lifted: bool = grip.height > 0.064
	var start: Vector3 = arena.robot.global_position
	var initial_yaw: float = arena.robot.rotation.y
	var initial_rel: Array = []
	for s in stack: initial_rel.append(stack[0].to_local(s.global_position))
	var max_shear := 0.0
	var max_tilt := 0.0
	var free_always := true
	var max_yaw := 0.0
	var first_rotation_block := {}
	var v := 0.0
	var w := 0.0
	var dt := 1.0/hz
	for tick in range(int(3.0*hz)+1):
		var t := tick*dt
		var bottom: Vector3 = stack[0].global_position
		for j in [1,2]:
			var s: RigidBody3D = stack[j]
			var rel: Vector3 = stack[0].to_local(s.global_position) - initial_rel[j]
			max_shear = maxf(max_shear,Vector2(rel.x,rel.z).length())
			max_tilt = maxf(max_tilt,rad_to_deg(acos(clampf(s.global_basis.y.normalized().dot(Vector3.UP),-1,1))))
			free_always = free_always and not s.freeze
		max_yaw = maxf(max_yaw,absf(arena.robot.rotation.y-initial_yaw))
		if tick % int(hz/30) == 0:
			var positions := []
			for s in stack:
				var q: Quaternion = s.global_basis.get_rotation_quaternion()
				positions.append({"position_m":pose(s.global_position),"quaternion_xyzw":[q.x,q.y,q.z,q.w]})
			out.store_line(JSON.stringify({"kind":"sample","mode":mode,"mu":mu,"hz":hz,"t_s":t,"robot_position_m":pose(arena.robot.global_position),"robot_yaw_rad":arena.robot.rotation.y,"cartons":positions}))
		if tick == int(3.0*hz): break
		var active := t < 1.8
		var target_v := 0.30 if active and mode in ["translation","combined","braking"] else 0.0
		var target_w := 0.8 if active and mode in ["rotation","combined"] else 0.0
		var acceleration := 3.0 if mode == "braking" else 0.6
		v = move_toward(v,target_v,acceleration*dt)
		w = move_toward(w,target_w,1.5*dt)
		var yaw_before: float = arena.robot.rotation.y
		arena.move_robot_body(arena.robot,grip,null,Vector3(0,-v,w),dt)
		if w > 0.1 and absf(arena.robot.rotation.y - yaw_before) < 0.000001 and first_rotation_block.is_empty():
			var candidate: Transform3D = arena.robot.global_transform.rotated_local(Vector3.UP,w*dt)
			var query := PhysicsShapeQueryParameters3D.new()
			query.exclude = grip.excluded_rids()
			query.collision_mask = arena.robot.collision_mask
			var colliders := []
			for child in arena.robot.get_children():
				if child is CollisionShape3D and not child.disabled:
					query.shape = child.shape
					query.transform = candidate * child.transform
					for contact in arena.get_world_3d().direct_space_state.intersect_shape(query, 8):
						var collider: Object = contact.collider
						colliders.append({"robot_shape":str(child.name),"collider":str(collider.name),"class":collider.get_class(),"stone_index":arena.stones.find(collider) if collider is RigidBody3D else -1})
			var payload_shape := BoxShape3D.new()
			payload_shape.size = grip.STONE_SIZE - Vector3(0.004,0.004,0.004)
			query.shape = payload_shape
			query.transform = candidate * grip.held_relative
			query.collision_mask = 3
			var payload_contacts := []
			for contact in arena.get_world_3d().direct_space_state.intersect_shape(query, 32):
				var other: Object = contact.collider
				payload_contacts.append({"collider":str(other.name),"class":other.get_class(),"stone_index":arena.stones.find(other) if other is RigidBody3D else -1})
			first_rotation_block = {"t_s":t,"yaw_rad":yaw_before,"robot_shape_contacts":colliders,"payload_contacts":payload_contacts,"payload_clear":grip.payload_clear(candidate * grip.held_relative)}
		grip.advance(dt)
		await physics_frame
	var result := {"kind":"result","mode":mode,"mu":mu,"hz":hz,"grasped":grasped,"lifted":lifted,"held_final":grip.held==stack[0],"upper_free_always":free_always,"robot_distance_m":start.distance_to(arena.robot.global_position),"max_yaw_rad":max_yaw,"max_shear_m":max_shear,"max_tilt_deg":max_tilt,"top_height_m":stack[2].global_position.y,"status":grip.status}
	result["first_rotation_block"] = first_rotation_block
	out.store_line(JSON.stringify(result))
	print(JSON.stringify(result))
	arena.queue_free()
	await process_frame
	return result

func run() -> void:
	var path := ""
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--out="): path = arg.trim_prefix("--out=")
		if arg.begins_with("--hz="): hz = int(arg.trim_prefix("--hz="))
	if path.is_empty() or hz not in [120,240,480,960]:
		push_error("Pass --out=PATH --hz=120|240|480|960")
		quit(2)
		return
	Engine.physics_ticks_per_second = hz
	out = FileAccess.open(path,FileAccess.WRITE)
	if out == null:
		quit(2)
		return
	for mu in [0.2,0.6]:
		for mode in ["stationary","translation","rotation","combined","braking"]:
			await trial(mode,mu)
	out.close()
	quit()

extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena=load("res://arena.gd").new()
	assert(absf(arena.contact_impulse(6.0,.09,1.0,1.0)-6.0*.09/6.09)<.000001)
	assert(arena.contact_impulse(1.0,.09,1.0,1.0)<arena.contact_impulse(6.0,.09,1.0,1.0))
	assert(absf(arena.contact_impulse(6.0,.09,10.0,1.0/120.0)-.1)<.000001)
	assert(arena.contact_impulse(6.0,.09,-1.0,1.0)==0.0)
	var world:=Node3D.new()
	root.add_child(world)
	var wall:=StaticBody3D.new()
	var moving:=RigidBody3D.new()
	world.add_child(wall)
	world.add_child(moving)
	moving.position=Vector3(1,0,0)
	moving.linear_velocity=Vector3(0,0,-.2)
	var fixed_contacts: Array[Dictionary]=[{"collider":wall}]
	var dynamic_contacts: Array[Dictionary]=[{"collider":moving}]
	var mixed: Array[Dictionary]=[{"collider":moving},{"collider":wall}]
	assert(arena.has_fixed_contact(fixed_contacts))
	assert(not arena.has_fixed_contact(dynamic_contacts))
	assert(arena.has_fixed_contact(mixed))
	assert(arena.push_rotation_blockers(dynamic_contacts,Vector3.ZERO,1.0,1.0/120.0))
	# A moving object must not cancel the fixed-wall guard.
	assert(not (arena.push_rotation_blockers(mixed,Vector3.ZERO,1.0,1.0/120.0) and not arena.has_fixed_contact(mixed)))
	var held:=RigidBody3D.new()
	var upper:=RigidBody3D.new()
	world.add_child(held)
	world.add_child(upper)
	upper.position=Vector3(.01,.109,0)
	upper.linear_velocity=Vector3(0,0,-.2)
	var stack_contacts: Array[Dictionary]=[{"collider":upper}]
	assert(arena.is_supported_carton(held,upper))
	assert(not arena.push_rotation_blockers(stack_contacts,Vector3.ZERO,1.0,1.0/120.0,held))
	upper.position=Vector3(.01,0,-.20)
	assert(not arena.is_supported_carton(held,upper))
	upper.position=Vector3(0,.109,0)
	var top:=RigidBody3D.new()
	world.add_child(top)
	top.position=Vector3(0,.218,0)
	held.mass=.09
	upper.mass=.09
	top.mass=.09
	arena.stones.append_array([held,upper,top])
	assert(absf(arena.supported_contact_mass(held)-.27)<.00001)
	# Layers shifted by a first contact still load the bottom carton.
	upper.position=Vector3(.012,.109,.035)
	top.position=Vector3(.02,.218,.05)
	assert(absf(arena.supported_contact_mass(held)-.27)<.00001)
	# A carton whose centre is past the edge no longer rests on the stack.
	upper.position=Vector3(0,.109,.08)
	top.position=Vector3(0,.218,.16)
	assert(absf(arena.supported_contact_mass(held)-.09)<.00001)
	upper.position=Vector3(0,.109,0)
	top.position=Vector3(0,.218,0)
	upper.collision_layer=0
	assert(absf(arena.supported_contact_mass(held)-.09)<.00001)
	print("PASS movable, fixed, mixed and supported-carton contact policy")
	world.queue_free()
	arena.free()
	quit()

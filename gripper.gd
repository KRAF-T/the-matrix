extends Node3D

# Envelope and positions derived from the V3 REV4 study; contacts are simplified.
const LEVELS := [0.055, 0.165, 0.275]
const LIFT_HEIGHT := 0.2825
const JAW_OPEN := 0.163
const JAW_CONTACT := 0.160
const STONE_CENTER_Z := -0.250
const LIFT_SPEED := 0.10
const JAW_SPEED := 0.06
const STONE_SIZE := Vector3(0.320, 0.109, 0.110)

var jaw_open := JAW_OPEN
var jaw_contact := JAW_CONTACT
var stone_center_z := STONE_CENTER_Z
var jaw_dimensions := Vector3(0.012, 0.045, 0.14)
var robot: CharacterBody3D
var stones: Array[RigidBody3D]
var jaws: Array[Node3D] = []
var bridge: Node3D
var height := 0.055
var target_height := 0.055
var opening := JAW_OPEN
var target_opening := JAW_OPEN
var held: RigidBody3D
var held_relative := Transform3D.IDENTITY
var status := "ouverte"
var pending_close := false
var jaw_collisions: Array[CollisionShape3D] = []
var bridge_collision: CollisionShape3D


func setup(body: CharacterBody3D, candidates: Array[RigidBody3D], config: Dictionary = {}) -> void:
	jaw_open = float(config.get("jaw_open_m", JAW_OPEN))
	jaw_contact = float(config.get("jaw_contact_m", JAW_CONTACT))
	stone_center_z = float(config.get("stone_center_z_m", STONE_CENTER_Z))
	var dims: Array = config.get("jaw_dimensions_m", [0.012, 0.045, 0.14])
	assert(dims.size() == 3 and jaw_open >= jaw_contact and jaw_contact > 0)
	jaw_dimensions = Vector3(float(dims[0]), float(dims[1]), float(dims[2]))
	assert(jaw_dimensions.x > 0 and jaw_dimensions.y > 0 and jaw_dimensions.z > 0)
	opening = jaw_open
	target_opening = jaw_open
	robot = body
	stones = candidates
	bridge = Node3D.new()
	add_child(bridge)
	var metal := StandardMaterial3D.new()
	metal.albedo_color = Color("#98aab6")
	var pad := StandardMaterial3D.new()
	pad.albedo_color = Color("#262f38")
	add_part(bridge, Vector3(0.30, 0.018, 0.018), Vector3(0, 0, -0.16), metal)
	# Keep a 1 mm horizontal buffer around visible parts at wall contacts.
	bridge_collision = make_collision(Vector3(0.302, 0.018, 0.020))
	for side in [-1.0, 1.0]:
		var jaw := Node3D.new()
		bridge.add_child(jaw)
		jaws.append(jaw)
		jaw_collisions.append(make_collision(jaw_dimensions + Vector3(0.002, 0, 0.002)))
		add_part(jaw, jaw_dimensions, Vector3(0, 0, -0.22), metal)
		add_part(jaw, Vector3(0.006, 0.028, 0.028), Vector3(-side * 0.009, 0, stone_center_z), pad)
	update_visuals()


func make_collision(dimensions: Vector3) -> CollisionShape3D:
	var shape := BoxShape3D.new()
	shape.size = dimensions
	shape.margin = 0.001
	var collision := CollisionShape3D.new()
	collision.shape = shape
	robot.add_child(collision)
	return collision


func add_part(parent: Node3D, dimensions: Vector3, pos: Vector3, mat: Material) -> void:
	var mesh := BoxMesh.new()
	mesh.size = dimensions
	var part := MeshInstance3D.new()
	part.mesh = mesh
	part.position = pos
	part.material_override = mat
	parent.add_child(part)


func set_level(index: int) -> void:
	target_height = LEVELS[index]
	status = "déplacement"


func lift_clearance() -> void:
	target_height = LIFT_HEIGHT
	status = "levage"


func open() -> void:
	pending_close = false
	target_opening = jaw_open
	if is_instance_valid(held):
		robot.remove_collision_exception_with(held)
		held.freeze = false
		held.sleeping = false
		held = null
	status = "ouverte"


func close() -> void:
	if is_instance_valid(held):
		return
	pending_close = true
	target_opening = jaw_contact
	status = "fermeture"


func advance(delta: float) -> void:
	var next_opening := move_toward(opening, target_opening, JAW_SPEED * delta)
	if geometry_clear(height, next_opening):
		opening = next_opening
	else:
		status = "mors bloqués"
		if pending_close:
			pending_close = false
			try_grasp()
	if pending_close and is_equal_approx(opening, jaw_contact):
		pending_close = false
		try_grasp()
	var next_height := move_toward(height, target_height, LIFT_SPEED * delta)
	if not is_equal_approx(height, next_height) and not geometry_clear(next_height, opening):
		next_height = height
		status = "mors bloqués"
	if is_instance_valid(held):
		var candidate := robot.global_transform * held_relative
		candidate.origin.y += next_height - height
		if not payload_clear(candidate, next_height > height):
			next_height = height
			status = "levage bloqué"
		else:
			held.global_transform = candidate
			held_relative = robot.global_transform.affine_inverse() * candidate
	height = next_height
	update_visuals()


func update_visuals() -> void:
	bridge.position.y = height
	jaws[0].position.x = -opening - 0.009
	jaws[1].position.x = opening + 0.009
	bridge_collision.position = Vector3(0, height, -0.16)
	jaw_collisions[0].position = Vector3(-opening - 0.009, height, -0.22)
	jaw_collisions[1].position = Vector3(opening + 0.009, height, -0.22)


func geometry_clear(next_height: float, next_opening: float) -> bool:
	var query := PhysicsShapeQueryParameters3D.new()
	query.collision_mask = 3
	var excluded: Array[RID] = [robot.get_rid()]
	if is_instance_valid(held):
		excluded.append(held.get_rid())
	query.exclude = excluded
	var positions := [
		Vector3(0, next_height, -0.16),
		Vector3(-next_opening - 0.009, next_height, -0.22),
		Vector3(next_opening + 0.009, next_height, -0.22)
	]
	var shapes := [bridge_collision, jaw_collisions[0], jaw_collisions[1]]
	for i in range(shapes.size()):
		query.shape = shapes[i].shape
		query.transform = robot.global_transform * Transform3D(Basis.IDENTITY, positions[i])
		if not get_world_3d().direct_space_state.intersect_shape(query, 1).is_empty():
			return false
	return true


func try_grasp() -> void:
	var best: RigidBody3D
	var best_error := INF
	for stone in stones:
		if not is_instance_valid(stone) or stone.freeze:
			continue
		var local := robot.to_local(stone.global_position)
		var orientation := absf(robot.global_basis.x.dot(stone.global_basis.x))
		var error := absf(local.x) + absf(local.z - stone_center_z) + absf(local.y - height)
		if absf(local.x) <= 0.003 and absf(local.z - stone_center_z) <= 0.018 \
				and absf(local.y - height) <= 0.008 and orientation >= 0.995 and error < best_error:
			best = stone
			best_error = error
	if best == null:
		status = "aucune pierre alignée"
		return
	held = best
	held_relative = robot.global_transform.affine_inverse() * held.global_transform
	held.linear_velocity = Vector3.ZERO
	held.angular_velocity = Vector3.ZERO
	held.freeze_mode = RigidBody3D.FREEZE_MODE_KINEMATIC
	held.freeze = true
	robot.add_collision_exception_with(held)
	status = "pierre saisie"


func payload_clear(target: Transform3D, rising := false) -> bool:
	if not is_instance_valid(held):
		return true
	var shape := BoxShape3D.new()
	shape.size = STONE_SIZE - Vector3(0.004, 0.004, 0.004)
	var query := PhysicsShapeQueryParameters3D.new()
	query.shape = shape
	query.transform = target
	query.collision_mask = 3
	query.exclude = [held.get_rid(), robot.get_rid()]
	var space := get_world_3d().direct_space_state
	var contacts := space.intersect_shape(query, 32)
	if contacts.is_empty():
		return true
	if not rising:
		return false
	query.transform = held.global_transform
	var previous_contacts := space.intersect_shape(query, 32)
	for contact in contacts:
		var existing := false
		for previous in previous_contacts:
			if previous.rid == contact.rid:
				existing = true
				break
		var collider := contact.collider as Node3D
		if not existing or collider == null or collider.global_position.y >= held.global_position.y:
			return false
	return true

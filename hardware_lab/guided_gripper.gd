extends "res://gripper.gd"
## Experimental side guides; the original capture criterion remains unchanged.
## The rails are real robot collision shapes; no automatic centring or pose truth.
const RAIL_LENGTH := 0.16
const RAIL_WIDTH := 0.008
const RAIL_HEIGHT := 0.045
const RAIL_ANGLE := 0.204
const RAIL_Z := -0.285
const RAIL_X := 0.1795
var rails: Array[CollisionShape3D] = []
var rail_visuals: Array[MeshInstance3D] = []

func setup(body: CharacterBody3D, candidates: Array[RigidBody3D], config: Dictionary = {}) -> void:
	super.setup(body, candidates, config)
	for side in [-1.0, 1.0]:
		var shape := BoxShape3D.new()
		shape.size = Vector3(RAIL_WIDTH, RAIL_HEIGHT, RAIL_LENGTH)
		shape.margin = 0.001
		var collider := CollisionShape3D.new()
		collider.shape = shape
		collider.rotation.y = -side * RAIL_ANGLE
		robot.add_child(collider)
		rails.append(collider)
		var visible := MeshInstance3D.new()
		var box := BoxMesh.new()
		box.size = shape.size
		visible.mesh = box
		visible.rotation.y = collider.rotation.y
		var material := StandardMaterial3D.new()
		material.albedo_color = Color(0.1, 0.55, 0.75)
		visible.material_override = material
		bridge.add_child(visible)
		rail_visuals.append(visible)
	update_visuals()

func update_visuals() -> void:
	super.update_visuals()
	for i in range(rails.size()):
		var side := -1.0 if i == 0 else 1.0
		rails[i].position = Vector3(side * RAIL_X, height, RAIL_Z)
		rail_visuals[i].position = Vector3(side * RAIL_X, 0, RAIL_Z)

func geometry_clear(next_height: float, next_opening: float) -> bool:
	if not super.geometry_clear(next_height, next_opening):
		return false
	if rails.is_empty():
		return true
	var query := PhysicsShapeQueryParameters3D.new()
	query.collision_mask = 3
	# The V2 stack gripper also carries the upper stones; they are part of the
	# payload, not external obstacles for the guide-clearance query.
	query.exclude = excluded_rids()
	for i in range(rails.size()):
		var side := -1.0 if i == 0 else 1.0
		query.shape = rails[i].shape
		query.transform = robot.global_transform * Transform3D(Basis(Vector3.UP, -side * RAIL_ANGLE), Vector3(side * RAIL_X, next_height, RAIL_Z))
		if not get_world_3d().direct_space_state.intersect_shape(query, 1).is_empty():
			return false
	return true

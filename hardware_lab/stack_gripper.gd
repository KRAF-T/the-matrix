extends "res://gripper.gd"
## Experimental bottom-stone lift. Upper stones remain free rigid bodies.
## Pre-existing contacts above the payload are allowed during upward motion.
## This does not model grip force, compliance, or verify stack stability.
const CONTACT_MARGIN := 0.006

func payload_clear(target: Transform3D, rising := false) -> bool:
	if not rising or not is_instance_valid(held):
		return super.payload_clear(target, rising)
	var space := get_world_3d().direct_space_state
	var query := PhysicsShapeQueryParameters3D.new()
	var shape := BoxShape3D.new()
	shape.size = STONE_SIZE - Vector3(0.004, 0.004, 0.004)
	query.shape = shape
	query.collision_mask = 3
	query.exclude = [held.get_rid(), robot.get_rid()]
	query.transform = target
	var future := space.intersect_shape(query, 32)
	if future.is_empty():
		return true
	# Query the actual existing contact neighborhood, including the thin physics
	# solver gap. This does not freeze or attach any supporting body.
	var proximity := BoxShape3D.new()
	proximity.size = STONE_SIZE + Vector3(0.0, CONTACT_MARGIN * 2.0, 0.0)
	query.shape = proximity
	query.transform = held.global_transform
	var current := space.intersect_shape(query, 32)
	for contact in future:
		var other := contact.collider as RigidBody3D
		if other == null or other.freeze or other.global_position.y <= held.global_position.y:
			return false
		var supported := false
		for near in current:
			if near.rid == contact.rid:
				supported = true
				break
		if not supported:
			return false
	return true

## Raise the bottom stone 10 mm from level 1; this is a fixed experimental stroke.
func lift_stack() -> void:
	target_height = LEVELS[0] + 0.010
	status = "levage"

extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	var grip = arena.gripper
	var shape: BoxShape3D = grip.jaw_collisions[0].shape
	var visual_thickness := 0.012
	var collision_extra := (shape.size.x - visual_thickness) / 2.0
	var nominal_gap_open: float = 2.0 * (grip.JAW_OPEN + 0.009 - shape.size.x / 2.0)
	var nominal_gap_closed: float = 2.0 * (grip.JAW_CONTACT + 0.009 - shape.size.x / 2.0)
	var stone_width: float = grip.STONE_SIZE.x
	print("Jaw collision buffer=%.3f mm, open gap=%.1f mm, closed gap=%.1f mm, stone=%.1f mm" % [collision_extra * 1000, nominal_gap_open * 1000, nominal_gap_closed * 1000, stone_width * 1000])
	if absf(collision_extra - 0.001) > 0.00001 or nominal_gap_open <= stone_width or nominal_gap_closed <= stone_width:
		push_error("Collision buffer changes nominal grasp clearance")
		quit(1)
		return
	quit(0)

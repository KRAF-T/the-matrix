extends SceneTree
const Directional = preload("res://hardware_lab/directional_sensor.gd")
const Contact = preload("res://hardware_lab/contact_sensor.gd")

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var node := Node3D.new()
	root.add_child(node)
	await process_frame
	var space := node.get_world_3d().direct_space_state
	var sensor = Directional.new({"frequency_hz": 100.0, "latency_s": 0.0, "min_range_m": 0.2, "max_range_m": 8.0})
	var contact = Contact.new({"frequency_hz": 100.0, "latency_s": 0.0})
	var ranges := 0
	var contacts := 0
	for tick in range(120):
		var t := float(tick) / 120.0
		sensor.update(space, Transform3D.IDENTITY, t)
		contact.update(space, Transform3D.IDENTITY, t)
		ranges += sensor.poll(t).size()
		contacts += contact.poll(t).size()
	# One late update must not manufacture one sample per missed deadline.
	sensor.reset(0.0)
	sensor.update(space, Transform3D.IDENTITY, 0.0)
	sensor.poll(0.0)
	sensor.update(space, Transform3D.IDENTITY, 0.5)
	var after_gap: int = sensor.poll(0.5).size()
	print(JSON.stringify({"physics_hz":120,"requested_hz":100,"range_count":ranges,"contact_count":contacts,"late_update_count":after_gap}))
	quit(0 if ranges == 100 and contacts == 100 and after_gap == 1 else 1)

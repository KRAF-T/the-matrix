extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	if not arena.camera_evaluation_enabled or arena.evaluation_markers.is_empty():
		push_error("Camera evaluation was not explicitly enabled")
		quit(1)
		return
	await physics_frame
	arena.capture_camera_truth("central", 7, arena.cameras[1], 0.25)
	var snapshot: Dictionary = arena.camera_truth_queue.back()
	if snapshot.camera_id != "central" or snapshot.sequence != 7 or snapshot.time_s != 0.25 or snapshot.session_id != arena.sensor_session_id or snapshot.markers.is_empty():
		push_error("Acquisition truth identity or geometry missing")
		quit(1)
		return
	var marker: Dictionary = snapshot.markers[0]
	if marker.corners_optical_m.size() != 4 or marker.visible_corners.size() != 4 or marker.position_optical_m[2] <= 0:
		push_error("Invalid camera truth geometry")
		quit(1)
		return
	print("Opt-in acquisition truth has camera sequence, time and marker geometry.")
	quit()

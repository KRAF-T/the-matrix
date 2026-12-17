extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	for id in ["camera_central", "camera_lateral", "camera_robot"]:
		arena.sensor_scheduler.sensors[id].enabled = false
	arena.match_started = true
	for i in range(125):
		await physics_frame
	var scans: Array = arena.lidar_samples
	if scans.size() < 9 or scans.size() > 11:
		push_error("Headless LiDAR did not acquire at its configured rate: %d" % scans.size())
		quit(1)
		return
	for index in range(scans.size()):
		var scan: Dictionary = scans[index]
		if scan.metadata.sequence != index or scan.metadata.frame_id != "lidar" or scan.distances_m.size() != 450:
			push_error("Invalid LiDAR sequence, frame or scan size")
			quit(1)
			return
		if scan.end_time_s <= scan.start_time_s or scan.point_time_offsets_s.size() != 450:
			push_error("LiDAR acquisition timestamps are missing or instantaneous")
			quit(1)
			return
		var previous := -1.0
		for offset in scan.point_time_offsets_s:
			if offset < previous or scan.start_time_s + offset > scan.end_time_s + 0.000001:
				push_error("Invalid LiDAR point timestamp")
				quit(1)
				return
			previous = offset
	print("Headless LiDAR: %d contiguous scans with all cameras disabled." % scans.size())
	quit()

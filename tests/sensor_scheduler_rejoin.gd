extends SceneTree
## A sensor disabled and re-enabled must fall back on the global tick grid shared with the others.

func _init() -> void:
	var Scheduler = load("res://sensor_scheduler.gd")
	var scheduler = Scheduler.new(60)
	scheduler.configure("camera_central", 30)
	scheduler.configure("camera_robot", 30)
	scheduler.configure("imu", 60)
	var due_ticks := {"camera_central": [], "camera_robot": []}
	for step in range(400):
		if step == 101:
			scheduler.sensors.camera_robot.enabled = false
		if step == 250:  # re-enabled on an odd tick: an accumulated phase would stay shifted by one tick
			scheduler.sensors.camera_robot.enabled = true
		for sample in scheduler.advance():
			if due_ticks.has(sample.sensor_id):
				due_ticks[sample.sensor_id].append(scheduler.tick)
	for tick in due_ticks.camera_robot:
		assert(tick in due_ticks.camera_central, "robot sampled on tick %d, central did not" % tick)
	assert(due_ticks.camera_robot.size() > 0 and due_ticks.camera_robot.back() > 300)
	# Always-enabled sensors keep their original cadence and gap-free sequences.
	assert(scheduler.sensors.camera_central.sequence == 200 and scheduler.sensors.imu.sequence == 400)
	print("SENSOR_SCHEDULER_REJOIN ok")
	quit(0)

extends SceneTree
## CONTROL-LOOP-STABILITY-001: motion commands go through a bounded, timestamped queue and take effect at the start
## of the next physics tick, for both robots; the bridges are also served at every physics tick.

func _initialize() -> void:
	call_deferred("run")


func fail(message: String) -> void:
	push_error(message)
	quit(1)


func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	await physics_frame
	if not arena.dual_robot or arena.match_bridge == null or arena.other_bridge == null:
		return fail("dual robot bridges missing")
	if not arena.bridge_physics_poll or not arena.isolate_camera_draws:
		return fail("loop timing defaults changed")
	var yellow = arena.match_bridge
	var blue = arena.other_bridge
	# Not started: queued commands are discarded at the next tick.
	yellow.submit_motion("drive", Vector3(0, 1, 0), PackedFloat32Array())
	await physics_frame
	if arena.remote_drive != Vector3.ZERO:
		return fail("command applied before the match started")
	arena.match_started = true
	# Queued, not applied before the tick; then applied at the start of the tick with its watchdog.
	var tick: int = arena.physics_tick
	yellow.submit_motion("drive", Vector3(0, 0.5, 0), PackedFloat32Array())
	blue.submit_motion("drive", Vector3(0, -0.5, 0), PackedFloat32Array())
	if arena.remote_drive != Vector3.ZERO or yellow.motion_queue.size() != 1:
		return fail("command was not queued")
	await physics_frame
	if arena.physics_tick != tick + 1:
		return fail("expected one physics tick")
	if arena.remote_drive != Vector3(0, 0.5, 0) or arena.other_drive != Vector3(0, -0.5, 0):
		return fail("queued commands not applied at the next tick for both robots")
	# The watchdog runs from the tick that applied the command (0.5 s of simulation time).
	if arena.remote_deadline > arena.simulation_time + 0.5 + 1e-6 or arena.remote_deadline < arena.simulation_time + 0.45:
		return fail("watchdog deadline not set at application: %f vs %f" % [arena.remote_deadline, arena.simulation_time])
	# Several commands within one tick: the latest wins, the others are counted as superseded.
	yellow.submit_motion("drive", Vector3(0.1, 0, 0), PackedFloat32Array())
	yellow.submit_motion("wheels", Vector3.ZERO, PackedFloat32Array([0.2, 0.2, 0.2, 0.2]))
	yellow.submit_motion("drive", Vector3(0, 0, 0.3), PackedFloat32Array())
	await physics_frame
	if arena.remote_drive != Vector3(0, 0, 0.3) or not arena.remote_wheels.is_empty() or yellow.motion_superseded < 2:
		return fail("latest command did not win")
	# Bounded queue.
	for i in range(yellow.MOTION_QUEUE_LIMIT + 3):
		yellow.submit_motion("drive", Vector3(0, float(i) / 20.0, 0), PackedFloat32Array())
	if yellow.motion_queue.size() != yellow.MOTION_QUEUE_LIMIT or yellow.motion_dropped != 3:
		return fail("queue not bounded")
	# stop clears the watchdog; clear_motion (disconnect path) forgets queued commands.
	yellow.submit_motion("stop", Vector3.ZERO, PackedFloat32Array())
	await physics_frame
	if arena.remote_drive != Vector3.ZERO or arena.remote_deadline != 0.0:
		return fail("stop not applied")
	blue.submit_motion("drive", Vector3(0, 1, 0), PackedFloat32Array())
	blue.clear_motion()
	await physics_frame
	if arena.other_drive != Vector3.ZERO or not blue.motion_queue.is_empty():
		return fail("clear_motion kept a queued command")
	# The watchdog still stops a robot whose controller goes silent.
	yellow.submit_motion("drive", Vector3(0, 1, 0), PackedFloat32Array())
	for i in range(70):
		await physics_frame
	var stopped: Vector3 = arena.robot.global_position
	for i in range(10):
		await physics_frame
	if arena.robot.global_position.distance_to(stopped) > 0.002:
		return fail("watchdog did not stop the robot")
	print("Bridge motion queue: applied at the next tick, latest wins, bounded, watchdog kept")
	quit(0)

extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var arena = load("res://main.tscn").instantiate()
	root.add_child(arena)
	arena.match_started = true
	arena.remote_drive = Vector3(0, 1, 0)
	arena.remote_deadline = Time.get_ticks_msec() / 1000.0 + 10.0
	for i in range(120):
		await physics_frame
	assert(arena.encoder_samples.size() >= 98 and arena.encoder_samples.size() <= 100)
	var last: Dictionary = arena.encoder_samples.back()
	for ticks in last.cumulative_ticks:
		assert(ticks > 0)
	assert(last.metadata.sequence == arena.encoder_samples.size() - 1)
	var before: int = arena.encoder_samples.size()
	arena.paused = true
	for i in range(5):
		await physics_frame
	assert(arena.encoder_samples.size() == before)
	print("Encoder acquisition: %d samples, forward signs and pause verified." % before)
	quit()

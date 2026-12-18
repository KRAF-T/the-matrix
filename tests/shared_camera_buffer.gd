extends SceneTree

func _initialize() -> void:
	call_deferred("run")

func run() -> void:
	var stream = preload("res://camera_stream.gd").new()
	root.add_child(stream)
	stream.session_id = "blue-wire"
	var frame := {"sensor_id": "central", "sequence": 0, "frame_id": "camera_central",
		"acquisition_time_s": 1.0, "acquisition_monotonic_us": 10,
		"valid": true, "schema_version": 1, "session_id": "yellow-wire",
		"match_session_id": "match", "owner_id": "shared", "calibration_id": "cal",
		"encoding": "jpeg", "width": 1, "height": 1, "payload_size": 3}
	stream.accept_shared_camera(frame, PackedByteArray([1, 2, 3]))
	assert(stream.shared_overwrites == 0 and not stream.shared_pending.is_empty())
	var first_size: int = stream.shared_pending.size()
	frame.sequence = 1
	stream.accept_shared_camera(frame, PackedByteArray([4, 5, 6]))
	assert(stream.shared_overwrites == 1 and stream.shared_pending.size() == first_size)
	assert(frame.session_id == "yellow-wire")
	print("Shared camera subscriber uses one bounded packet slot and counts overwrites")
	stream.queue_free()
	quit()

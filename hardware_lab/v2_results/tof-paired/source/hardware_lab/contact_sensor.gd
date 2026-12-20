extends RefCounted
## Binary overlap switch; it does not estimate force or identify the object.
var id: String
var team: String
var mount: Transform3D
var size: Vector3
var collision_mask: int
var period: float
var latency: float
var next_sample := 0.0
var pending: Array[Dictionary] = []
var shape := BoxShape3D.new()

func _init(config: Dictionary) -> void:
	id = str(config.get("id", "contact"))
	team = str(config.get("team", "yellow"))
	mount = config.get("mount", Transform3D.IDENTITY)
	size = config.get("size_m", Vector3(0.01, 0.02, 0.02))
	collision_mask = int(config.get("collision_mask", 1))
	latency = float(config.get("latency_s", 0.0))
	var rate := float(config.get("frequency_hz", 20.0))
	assert(rate > 0 and latency >= 0 and size.x > 0 and size.y > 0 and size.z > 0)
	period = 1.0 / rate
	shape.size = size

func update(space: PhysicsDirectSpaceState3D, pose: Transform3D, now: float, exclude: Array[RID] = []) -> void:
	if now + 0.0000001 < next_sample:
		return
	# Preserve phase without fabricating catch-up samples when physics is late.
	var elapsed_periods := maxi(1, int(floor((now - next_sample) / period + 0.0000001)) + 1)
	next_sample += elapsed_periods * period
	var query := PhysicsShapeQueryParameters3D.new()
	query.shape = shape
	query.transform = pose * mount
	query.collision_mask = collision_mask
	query.exclude = exclude
	query.collide_with_areas = false
	var active := not space.intersect_shape(query, 1).is_empty()
	pending.append({"id": id, "team": team, "timestamp_s": now, "available_at_s": now + latency,
		"frame": "sensor", "active": active})

func poll(now: float) -> Array[Dictionary]:
	var ready: Array[Dictionary] = []
	while not pending.is_empty() and float(pending[0].available_at_s) <= now + 0.0000001:
		ready.append(pending.pop_front())
	return ready

func reset(now: float) -> void:
	pending.clear()
	next_sample = now

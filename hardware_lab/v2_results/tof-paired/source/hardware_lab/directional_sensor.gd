extends RefCounted
## Experimental single-ray range sensor. Coordinates: Godot metres, local -Z forward.
## A miss, a return below min_range, and an unavailable sample are distinct.

var id: String
var team: String
var mount: Transform3D
var min_range: float
var max_range: float
var period: float
var latency: float
var noise_stddev: float
var collision_mask: int
var next_sample: float = 0.0
var pending: Array[Dictionary] = []
var rng := RandomNumberGenerator.new()

func _init(config: Dictionary) -> void:
	id = str(config.get("id", "directional"))
	team = str(config.get("team", "yellow"))
	mount = config.get("mount", Transform3D.IDENTITY)
	min_range = float(config.get("min_range_m", 0.2))
	max_range = float(config.get("max_range_m", 8.0))
	var frequency: float = float(config.get("frequency_hz", 10.0))
	assert(frequency > 0.0)
	period = 1.0 / frequency
	latency = float(config.get("latency_s", 0.0))
	noise_stddev = float(config.get("noise_stddev_m", 0.0))
	collision_mask = int(config.get("collision_mask", 1))
	rng.seed = int(config.get("seed", 1))
	assert(min_range >= 0.0 and max_range > min_range and period > 0.0 and latency >= 0.0 and noise_stddev >= 0.0)

## Call once per physics tick. No synthetic catch-up samples are invented.
## Exclude the robot's collision RIDs explicitly, so its body does not mask the ray.
func update(space: PhysicsDirectSpaceState3D, robot_pose: Transform3D, now: float, exclude: Array[RID] = []) -> void:
	if now + 0.0000001 < next_sample:
		return
	# Preserve the sampling phase on a discrete physics clock, skipping missed
	# deadlines rather than synthesizing observations for the past.
	var elapsed_periods := maxi(1, int(floor((now - next_sample) / period + 0.0000001)) + 1)
	next_sample += elapsed_periods * period
	var pose := robot_pose * mount
	var origin := pose.origin
	var direction := -pose.basis.z.normalized()
	var query := PhysicsRayQueryParameters3D.create(origin, origin + direction * max_range, collision_mask, exclude)
	query.collide_with_areas = false
	query.hit_from_inside = true
	var hit := space.intersect_ray(query)
	var status := "no_return"
	var distance: Variant = null
	if not hit.is_empty():
		var measured: float = origin.distance_to(hit.position)
		if measured < min_range:
			status = "below_min_range"
		else:
			status = "valid"
			distance = clampf(measured + rng.randfn(0.0, noise_stddev), min_range, max_range)
	pending.append({"id": id, "team": team, "timestamp_s": now, "available_at_s": now + latency,
		"frame": "sensor", "distance_m": distance, "status": status})

func poll(now: float) -> Array[Dictionary]:
	var ready: Array[Dictionary] = []
	while not pending.is_empty() and float(pending[0].available_at_s) <= now + 0.0000001:
		ready.append(pending.pop_front())
	return ready

## Discard samples from the previous trial and restart acquisition at `now`.
func reset(now: float) -> void:
	pending.clear()
	next_sample = now

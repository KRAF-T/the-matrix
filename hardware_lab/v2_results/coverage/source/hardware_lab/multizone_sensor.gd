extends RefCounted
## Simplified ToF depth map: one physical ray per zone, not an optical histogram.
const Directional = preload("res://hardware_lab/directional_sensor.gd")
var sensors: Array = []
var rows: int
var columns: int
var id: String
var team: String

func _init(config: Dictionary) -> void:
	id = str(config.get("id", "tof"))
	team = str(config.get("team", "yellow"))
	rows = int(config.get("rows", 4))
	columns = int(config.get("columns", 4))
	var horizontal := deg_to_rad(float(config.get("horizontal_fov_deg", 45.0)))
	var vertical := deg_to_rad(float(config.get("vertical_fov_deg", 45.0)))
	assert(rows > 0 and columns > 0 and rows <= 16 and columns <= 16 and horizontal > 0 and horizontal < PI and vertical > 0 and vertical < PI)
	var mounting: Transform3D = config.get("mount", Transform3D.IDENTITY)
	for row in range(rows):
		for column in range(columns):
			# Cell centres in a rectilinear image plane, top to bottom and left to right.
			var x := (2.0 * (column + 0.5) / columns - 1.0) * tan(horizontal / 2.0)
			var y := (1.0 - 2.0 * (row + 0.5) / rows) * tan(vertical / 2.0)
			var direction := Vector3(x, y, -1.0).normalized()
			var local := Transform3D(Basis.looking_at(direction, Vector3.UP), Vector3.ZERO)
			var zone_config := config.duplicate(true)
			zone_config["mount"] = mounting * local
			zone_config["seed"] = int(config.get("seed", 1)) + row * columns + column
			sensors.append(Directional.new(zone_config))

func update(space: PhysicsDirectSpaceState3D, pose: Transform3D, now: float, exclude: Array[RID] = []) -> void:
	for sensor in sensors:
		sensor.update(space, pose, now, exclude)

func poll(now: float) -> Array[Dictionary]:
	var frames: Array[Dictionary] = []
	var zone_results: Array = []
	for sensor in sensors:
		zone_results.append(sensor.poll(now))
	if zone_results.is_empty():
		return frames
	for frame_index in range(zone_results[0].size()):
		var first: Dictionary = zone_results[0][frame_index]
		var distances: Array = []
		var statuses: Array = []
		for zone in zone_results:
			assert(zone.size() == zone_results[0].size())
			distances.append(zone[frame_index].distance_m)
			statuses.append(zone[frame_index].status)
		frames.append({"id": id, "team": team, "timestamp_s": first.timestamp_s,
			"available_at_s": first.available_at_s, "frame": "sensor", "rows": rows,
			"columns": columns, "distances_m": distances, "statuses": statuses})
	return frames

func reset(now: float) -> void:
	for sensor in sensors:
		sensor.reset(now)

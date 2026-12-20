extends RefCounted
## Robot-scoped experimental sensor bank. No object identities or positions leave it.
const Directional = preload("res://hardware_lab/directional_sensor.gd")
const MultiSensor = preload("res://hardware_lab/multizone_sensor.gd")
const Contact = preload("res://hardware_lab/contact_sensor.gd")
const LIMIT := 128
var team: String
var robot: CharacterBody3D
var sensor_list: Array = []
var descriptors: Array = []
var queue: Array[Dictionary] = []
var sequences := {}

func _init(owner: String, body: CharacterBody3D, seed: int = 1, settings: Dictionary = {}) -> void:
	team = owner
	robot = body
	var defaults := [
		{"id": "front_range", "type": "directional_range", "position_m": [0, 0.055, 0], "rpy_rad": [0, 0, 0], "min_range_m": 0.02, "max_range_m": 3.0, "frequency_hz": 10.0, "latency_s": 0.05, "noise_stddev_m": 0.0, "collision_mask": 1},
		{"id": "front_tof", "type": "multizone_range", "position_m": [0, 0.055, 0], "rpy_rad": [0, 0, 0], "rows": 4, "columns": 4, "horizontal_fov_deg": 45.0, "vertical_fov_deg": 45.0, "min_range_m": 0.02, "max_range_m": 3.0, "frequency_hz": 10.0, "latency_s": 0.05, "noise_stddev_m": 0.0, "collision_mask": 1},
		{"id": "front_contact", "type": "binary_contact", "position_m": [0, 0.055, -0.25], "rpy_rad": [0, 0, 0], "size_m": [0.02, 0.04, 0.02], "frequency_hz": 20.0, "latency_s": 0.05, "collision_mask": 1}]
	for index in range(defaults.size()):
		var entry: Dictionary = defaults[index]
		var overrides: Dictionary = settings.get(entry.id, {})
		for key in overrides:
			assert(entry.has(key) or key == "enabled" or key == "seed")
			assert(key != "id" and key != "type")
			entry[key] = overrides[key]
		if not bool(entry.get("enabled", true)):
			continue
		var position: Array = entry.position_m
		var rpy: Array = entry.rpy_rad
		assert(position.size() == 3 and rpy.size() == 3)
		var config := entry.duplicate(true)
		config["mount"] = Transform3D(Basis.from_euler(Vector3(float(rpy[0]), float(rpy[1]), float(rpy[2])), EULER_ORDER_XYZ), Vector3(float(position[0]), float(position[1]), float(position[2])))
		config["team"] = team
		config["seed"] = int(entry.get("seed", seed + 100 * index))
		var sensor
		if entry.type == "directional_range":
			sensor = Directional.new(config)
		elif entry.type == "multizone_range":
			sensor = MultiSensor.new(config)
		else:
			var size: Array = entry.size_m
			assert(size.size() == 3)
			config["size_m"] = Vector3(float(size[0]), float(size[1]), float(size[2]))
			sensor = Contact.new(config)
		sensor_list.append(sensor)
		var descriptor := entry.duplicate(true)
		descriptor["seed"] = config.seed
		descriptor["forward_axis"] = "-Z"
		descriptor["coordinate_convention"] = "Godot local metres; Euler XYZ radians"
		descriptors.append(descriptor)

func configuration() -> Array:
	return descriptors.duplicate(true)

func advance(space: PhysicsDirectSpaceState3D, now: float) -> void:
	var exclude: Array[RID] = [robot.get_rid()]
	for sensor in sensor_list:
		sensor.update(space, robot.global_transform, now, exclude)
		for sample in sensor.poll(now):
			var id: String = sample.id
			sample["sequence"] = int(sequences.get(id, 0))
			sequences[id] = sample.sequence + 1
			queue.append(sample)
			if queue.size() > LIMIT:
				queue.pop_front()

func consume() -> Array[Dictionary]:
	var samples: Array[Dictionary] = queue.duplicate(true)
	queue.clear()
	return samples
